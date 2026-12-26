# Displacement from periodic phase differences

A periodic marking can produce identical images at two different positions.
This small C++17 analysis tool tests when two measured phases and an
independent bound on motion identify a single displacement. All test cases
are synthetic. It requires no camera images, device access or third-party libraries.

## Model

Let the rows of \(A\) be the two spatial frequency vectors in cycles per unit
distance. Let \(p\) be the prior prediction, \(r\) its position-error radius and
\(e\) an upper bound on the absolute error in each measured phase change.
For an unknown displacement \(x\), a winding pair \(n\) must satisfy

    ||x - p||₂ ≤ r
    ||A x - measured - n||∞ ≤ e

The decoder centres both phase residuals on the prediction and tests adjacent
integers along each axis. If the error envelope is too broad for this finite
search, it reports `broad`. For a fixed pair of integers, the possible positions
form a parallelogram. Its minimum distance to the prediction determines
whether this pair is possible.

- `unique` means one pair of integers was feasible. The returned vector is its
  phase-box centre. It may lie outside the prior disk when noise is nonzero.
- `ambiguous` means multiple pairs were possible. No displacement is selected.
- `impossible` indicates inconsistent bounds or measurements.
- `invalid` covers bad inputs and nearly dependent axes.

Use ordinary finite lengths with comparable scales. This is a floating-point
reference implementation, not interval arithmetic. The error bound applies to
the difference between exposures. Model uncertainty in the orientation,
pitch and prior must be accounted for separately.

## Self-test

Run from this directory.

```sh
c++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror -fno-fast-math -ffp-contract=off test_phase.cpp -o test_phase
./test_phase
```

The test compares the bounded search with a wider enumeration in the absence
of noise, then varies launch direction, axes, motion, prior radius and phase
error. Counts are deterministic checks of the decoder. They are not success
rates measured on a robot. A regression also demonstrates that a wrong motion
bound can turn an invisible full-period jump into a confident zero.
