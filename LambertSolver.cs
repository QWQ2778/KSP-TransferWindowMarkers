// Copyright (c) 2013-2014, Alex Moon
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// * Redistributions of source code must retain the above copyright
//   notice, this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
// * Neither the name of the <organization> nor the
//   names of its contributors may be used to endorse or promote products
//   derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
// ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
// WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL <COPYRIGHT HOLDER> BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

// Zero-revolution Lambert solution extracted from Transfer Window Planner.
// Upstream: TriggerAu/TransferWindowPlanner @ 7465e99af1d357d070279e3a57d9377758b8a21a
using System;

namespace TransferWindowMarkers
{
internal static class LambertSolver
{
    private const double HalfPi = Math.PI / 2.0;
    private const double MachineEpsilon = 2.2204460492503131e-16;

    internal static Vector3d Solve(double gravParameter, Vector3d pos1, Vector3d pos2, double timeOfFlight, bool longWay, out Vector3d v2)
	{
		// Based on Sun, F.T. "On the Minimum Time Trajectory and Multiple Solutions of Lambert's Problem"
		// AAS/AIAA Astrodynamics Conference, Provincetown, Massachusetts, AAS 79-164, June 25-27, 1979
		double r1 = pos1.magnitude;
		double r2 = pos2.magnitude;

		// Intermediate terms
		Vector3d deltaPos = pos2 - pos1;
		double c = deltaPos.magnitude;
		double m = r1 + r2 + c;
		double n = r1 + r2 - c;

        double angleParameter = Math.Sqrt(n / m);
		if (longWay) {
			angleParameter = -angleParameter;
		}

		double normalizedTime = 4.0 * timeOfFlight * Math.Sqrt(gravParameter / (m * m * m));
		double parabolicNormalizedTime = 2.0 / 3.0 * (1.0 - angleParameter * angleParameter * angleParameter);

		double x, y; // Path parameters
		Func<double,double> fy = (xn) => (angleParameter < 0) ? -Math.Sqrt(1.0 - angleParameter * angleParameter * (1.0 - xn * xn)) : Math.Sqrt(1.0 - angleParameter * angleParameter * (1.0 - xn * xn));
        if (RelativeError(normalizedTime, parabolicNormalizedTime) < 1e-6) { // Parabolic solution
			x = 1.0;
			y = (angleParameter < 0) ? -1 : 1;
        } else if (normalizedTime < parabolicNormalizedTime) { // Hyperbolic solution
            // Returns the difference between the normalized time for a path parameter of xn and normalizedTime for a hyperbolic orbit (xn > 1.0)
            Func<double,double> fdt = (xn) => {
                double yn = fy(xn);
                double g = Math.Sqrt(xn * xn - 1.0);
                double h = Math.Sqrt(yn * yn - 1.0);
                return (Acoth(yn / h) - Acoth(xn / g) + xn * g - yn * h) / (g * g * g) - normalizedTime;
            };

            Range bounds = new Range(1.0 + MachineEpsilon, 2.0);
            while (bounds.upper < 128.0 && fdt(bounds.upper) > 0.0) {
                bounds.lower = bounds.upper;
                bounds.upper *= 2.0;
            }

            x = FindRoot(bounds, 1e-6, fdt); // Solve for x
            y = fy(x);
		} else {
            double minimumEnergyNormalizedTime = Math.Acos(angleParameter) + angleParameter * Math.Sqrt(1 - angleParameter * angleParameter);

            if (RelativeError(normalizedTime, minimumEnergyNormalizedTime) < 1e-6) { // Minimum energy elliptical solution
                x = 0.0;
                y = fy(x);
            } else {
                // Returns the difference between the normalized time for a path parameter of xn and normalizedTime for an elliptical orbit (-1.0 < xn < 1.0)
                Func<double,double> fdt = (xn) =>
                {
                    double yn = fy(xn);
                    double g = Math.Sqrt(1.0 - xn * xn);
                    double h = Math.Sqrt(1.0 - yn * yn);
                    double result = (Acot(xn / g) - Math.Atan(h / yn) - xn * g + yn * h) / (g * g * g) - normalizedTime;
                    return result;
                };

                // Select our bounds based on the relationship between the known normalized times and normalizedTime
                Range bounds;
                if (normalizedTime > minimumEnergyNormalizedTime) { // Elliptical high path solution
                    bounds.lower = -1.0 + MachineEpsilon;
                    bounds.upper = 0.0;
                } else { // Elliptical low path solution
                    bounds.lower = 0.0;
                    bounds.upper = 1.0 - MachineEpsilon;
                }

                x = FindRoot(bounds, 1e-6, fdt); // Solve for x
                y = fy(x);
            }
		}

		double sqrtMu = Math.Sqrt(gravParameter);
		double invSqrtM = 1.0 / Math.Sqrt(m);
		double invSqrtN = 1.0 / Math.Sqrt(n);

		double vc = sqrtMu * (y * invSqrtN + x * invSqrtM);
		double vr = sqrtMu * (y * invSqrtN - x * invSqrtM);
		Vector3d ec = deltaPos * (vc / c);

        v2 = ec - pos2 * (vr / r2);
		return ec + pos1 * (vr / r1);
	}

	private struct Range
	{
		public double lower, upper;

		public Range(double lwr, double upr)
		{
			lower = lwr;
			upper = upr;
		}
	}


    private static double FindRoot(Range bounds, double tolerance, Func<double,double> f)
	{
		// Uses Brent's root finding method: http://math.fullerton.edu/mathews/n2003/BrentMethodMod.html
		double a = bounds.lower;
		double b = bounds.upper;
		double c = a;
		double fa = f(a);
		double fb = f(b);
		double fc = fa;
		double d = b - a;
		double e = d;

        tolerance *= 0.5d;

		for (int i = 0;; i++) {
			if (Math.Abs(fc) < Math.Abs(fb)) { // If c is closer to the root than b, swap b and c
				a = b;
				b = c;
				c = a;
				fa = fb;
				fb = fc;
				fc = fa;
			}

            double tol = 2.0 * MachineEpsilon * Math.Abs(b) + tolerance;
			double m = 0.5d * (c - b);

			if (fb == 0.0d || Math.Abs(m) <= tol) {
				return b;
			} else if (i > 100) {
				return double.NaN;
			}

			if (Math.Abs(e) < tol || Math.Abs(fa) <= Math.Abs(fb)) { // Use a bisection step
				d = e = m;
			} else {
				double p, q, r;
				double s = fb / fa;

				if (a == c) { // Use a linear interpolation step
					p = 2.0d * m * s;
					q = 1.0d - s;
				} else {  // Use inverse quadratic interpolation
					q = fa / fc;
					r = fb / fc;
					p = s * (2.0d * m * q * (q - r) - (b - a) * (r - 1.0d));
					q = (q - 1.0d) * (r - 1.0d) * (s - 1.0d);
				}

				if (p > 0.0d) {
					q = -q;
				} else {
					p = -p;
				}

				if (2.0d * p < Math.Min(3.0d * m * q - Math.Abs(tol * q), Math.Abs(e * q))) { // Verify interpolation
					e = d;
					d = p / q;
				} else { // Fall back to bisection
					d = e = m;
				}
			}

			a = b;
			fa = fb;

			if (Math.Abs(d) > tol) {
				b += d;
			} else {
				b += (m > 0 ? tol : -tol);
			}

			fb = f(b);

			if ((fb < 0 && fc < 0) || (fb > 0 && fc > 0)) { // Ensure fb and fc have different signs
				c = a;
				fc = fa;
				d = e = b - a;
			}
		}
	}
	
	
    private static double Acot(double x)
	{
		return HalfPi - Math.Atan(x);
	}

	private static double Acoth(double x)
	{
		return 0.5 * Math.Log((x + 1) / (x - 1));
	}

	
    private static double RelativeError(double a, double b)
    {
        return Math.Abs(1.0d - a / b);
    }
}
}
