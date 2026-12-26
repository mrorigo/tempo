# Numeric model

The core uses canonical exact rationals with signed arbitrary-precision integer
numerators and positive denominators. Zero is `0/1`. Construction reduces by
the greatest common divisor; all arithmetic applies the caller's
`NumericLimits` and returns an error when a configured bound is exceeded.
Arithmetic never rounds to fit a limit.

The initial policy allows 64-bit input numerator and denominator magnitudes,
512-bit normalized intermediate components, and 1024-bit raw arithmetic
temporaries. Operations check conservative raw-size bounds before constructing
products. These values are resource limits, not precision settings. A caller
may supply larger limits when the workload and allocation policy permit it.

## Polynomial representation

Power-basis coefficients are stored in ascending order. Bernstein coefficients
are stored in control-point order on the unit interval. Conversion,
degree-elevation, de Casteljau evaluation, splitting, and restriction use exact
rational operations. A Bernstein polynomial's range is enclosed by the minimum
and maximum of its control coefficients; subdivision can tighten that hull.

`StructureLimits` provides caller-configurable maximum coefficient/control
counts and path-segment counts. `Polynomial::new_bounded` and
`BernsteinPolynomial::new_bounded` check the supplied representation size before
normalization. `Path::new_bounded` checks both segment count and the fixed
control count of each segment. `Path::new` uses the documented default limits.
The compatibility `Polynomial::new` and `BernsteinPolynomial::new` constructors
remain unbounded; parsers accepting untrusted polynomial vectors should use the
bounded variants.

## Intervals and square roots

Intervals are closed and must have ordered rational endpoints. Addition,
subtraction, multiplication, and division use exact endpoint arithmetic.
Division rejects an interval that contains zero. For nonnegative rational
inputs, `sqrt_bracket` returns rational endpoints `lo` and `hi` such that
`lo² <= x <= hi²`; it uses deterministic midpoint bisection and charges each
refinement against `WorkBudget`.

For `x = 0`, the bracket is exactly `[0, 0]`. Other inputs begin with a
conservative integer upper bound and refine for the requested finite number of
steps. A coarse bracket remains sound and is not reported as an exact square
root.

## Geometry and length

Line and cubic Bézier controls retain exact order and coordinates. Restrictions
use exact de Casteljau splitting. A path is nonempty, exactly connected, and
contains no constant movement segment. Closed loops and self-intersections are
allowed because order is retained.

Regularity analysis factors common endpoint zeros from the derivative and
proves positivity of the squared deflated derivative using Bernstein hulls and
bounded subdivision. It reports `UnknownRegularity` when the configured budget
or depth cannot establish positivity. A rational midpoint with zero derivative
is reported as an unsupported cusp. The current implementation does not claim
an exact algebraic root witness for every irrational interior cusp.

Arc length is enclosed by chord lower bounds and control-polygon upper bounds.
Each Euclidean distance uses a certified square-root bracket. Subdivision
intersects refined bounds with the valid parent enclosure, so the reported
interval cannot widen. Failure to reach requested tolerance is represented by
`tolerance_met = false`, with the sound enclosure still returned.
