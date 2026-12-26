use num_bigint::BigInt;
use tempo::{
    BernsteinPolynomial, LengthConfig, NumericLimits, Path, Point2, Polynomial, Rational,
    RationalInterval, RegularityProof, Segment, StructureLimits, WorkBudget, arc_length_bounds,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

fn rational(numerator: i64, denominator: i64) -> Rational {
    Rational::new(BigInt::from(numerator), BigInt::from(denominator), limits())
        .expect("rational fixture value")
}

fn point(x: i64, y: i64) -> Point2 {
    Point2::new(rational(x, 1), rational(y, 1))
}

fn line_path() -> Path {
    Path::new(vec![Segment::Line([point(0, 0), point(3, 4)])], limits()).expect("valid line path")
}

#[test]
fn polynomial_power_and_bernstein_conversions_are_exact() {
    let polynomial = Polynomial::new(vec![rational(1, 1), rational(2, 1), rational(3, 1)]);
    let bernstein = polynomial
        .to_bernstein(2, limits())
        .expect("convert to Bernstein");
    assert_eq!(
        bernstein.controls(),
        &[rational(1, 1), rational(2, 1), rational(6, 1)]
    );
    assert_eq!(
        bernstein.to_power(limits()).expect("convert to power"),
        polynomial
    );
    assert_eq!(
        bernstein
            .evaluate(&rational(1, 2), limits())
            .expect("evaluate"),
        rational(11, 4)
    );
}

#[test]
fn exact_de_casteljau_split_and_restriction_preserve_curve_points() {
    let segment = Segment::CubicBezier([point(0, 0), point(0, 4), point(4, 4), point(4, 0)]);
    let middle = segment
        .evaluate(&rational(1, 2), limits())
        .expect("midpoint");
    assert_eq!(middle, point(2, 3));
    let left = segment
        .restrict(&rational(0, 1), &rational(1, 2), limits())
        .expect("left restriction");
    let right = segment
        .restrict(&rational(1, 2), &rational(1, 1), limits())
        .expect("right restriction");
    assert_eq!(left.end(), &middle);
    assert_eq!(right.start(), &middle);
    assert_eq!(
        left.evaluate(&rational(1, 1), limits()).expect("left end"),
        right
            .evaluate(&rational(0, 1), limits())
            .expect("right start")
    );
}

#[test]
fn power_and_bernstein_restrictions_preserve_reparameterized_values() {
    let polynomial = Polynomial::new(vec![rational(0, 1), rational(1, 1), rational(1, 1)]);
    let restricted = polynomial
        .restrict(&rational(1, 4), &rational(3, 4), limits())
        .expect("power restriction");
    assert_eq!(
        restricted
            .evaluate(&rational(1, 2), limits())
            .expect("restricted value"),
        polynomial
            .evaluate(&rational(1, 2), limits())
            .expect("original value")
    );
    let bernstein = polynomial
        .to_bernstein(2, limits())
        .expect("Bernstein conversion");
    let restricted = bernstein
        .restrict(&rational(1, 4), &rational(3, 4), limits())
        .expect("Bernstein restriction");
    assert_eq!(
        restricted
            .evaluate(&rational(1, 2), limits())
            .expect("restricted value"),
        polynomial
            .evaluate(&rational(1, 2), limits())
            .expect("original value")
    );
    assert_eq!(
        bernstein
            .elevate_degree(limits())
            .expect("degree elevation")
            .degree(),
        Some(3)
    );
}

#[test]
fn endpoint_degeneracy_is_deflated_and_cusp_is_not_certified() {
    let segment = Segment::CubicBezier([point(0, 0), point(0, 0), point(1, 0), point(2, 0)]);
    let mut budget = WorkBudget::new(0, 128, 0, 0);
    let regularity = segment
        .regularity(limits(), &mut budget, 12)
        .expect("regularity");
    assert_eq!(regularity.start_multiplicity, 1);
    assert_eq!(regularity.proof, RegularityProof::Regular);

    let cusp = Segment::CubicBezier([point(0, 0), point(1, 0), point(-1, 0), point(0, 0)]);
    let mut budget = WorkBudget::new(0, 128, 0, 0);
    let result = cusp
        .regularity(limits(), &mut budget, 12)
        .expect("bounded cusp analysis");
    assert_ne!(result.proof, RegularityProof::Regular);
}

#[test]
fn line_length_enclosure_contains_exact_five() {
    let path = line_path();
    let config = LengthConfig {
        absolute_tolerance: rational(1, 1000),
        max_depth: 4,
        sqrt_refinement_steps: 16,
    };
    let mut budget = WorkBudget::new(0, 100, 1000, 0);
    let bounds = arc_length_bounds(&path, &config, limits(), &mut budget).expect("length bounds");
    assert!(bounds.lower <= rational(5, 1));
    assert!(bounds.upper >= rational(5, 1));
    assert!(bounds.tolerance_met);
    assert_eq!(budget.usage()[1], 1);
}

#[test]
fn square_root_detects_perfect_rational_squares_without_refinement() {
    let value =
        RationalInterval::new(rational(100, 1), rational(100, 1)).expect("nonnegative singleton");
    let mut budget = WorkBudget::new(0, 0, 0, 0);
    let bracket = value
        .sqrt_bracket(0, limits(), &mut budget)
        .expect("exact integer square root");
    assert_eq!(bracket.lower, rational(10, 1));
    assert_eq!(bracket.upper, rational(10, 1));
    assert_eq!(budget.usage()[2], 0);
}

#[test]
fn path_constructor_rejects_empty_disconnected_and_constant_paths() {
    assert!(Path::new(Vec::new(), limits()).is_err());
    assert!(
        Path::new(
            vec![
                Segment::Line([point(0, 0), point(1, 0)]),
                Segment::Line([point(2, 0), point(3, 0)]),
            ],
            limits(),
        )
        .is_err()
    );
    assert!(Path::new(vec![Segment::Line([point(1, 1), point(1, 1)])], limits()).is_err());
}

#[test]
fn caller_structural_limits_bound_polynomial_and_path_shapes() {
    let structure = StructureLimits {
        max_polynomial_coefficients: 2,
        max_path_segments: 1,
    };
    assert!(matches!(
        Polynomial::new_bounded(vec![rational(0, 1); 3], structure),
        Err(tempo::PolyError::CoefficientLimitExceeded {
            supplied: 3,
            maximum: 2
        })
    ));
    assert!(matches!(
        BernsteinPolynomial::new_bounded(vec![rational(0, 1); 3], structure),
        Err(tempo::PolyError::CoefficientLimitExceeded {
            supplied: 3,
            maximum: 2
        })
    ));
    assert!(matches!(
        Path::new_bounded(
            vec![
                Segment::Line([point(0, 0), point(1, 0)]),
                Segment::Line([point(1, 0), point(2, 0)]),
            ],
            limits(),
            structure,
        ),
        Err(tempo::GeometryError::PathLimitExceeded {
            supplied: 2,
            maximum: 1
        })
    ));
    assert!(matches!(
        Path::new_bounded(
            vec![Segment::CubicBezier([
                point(0, 0),
                point(1, 0),
                point(2, 0),
                point(3, 0),
            ])],
            limits(),
            structure,
        ),
        Err(tempo::GeometryError::PolynomialLimitExceeded {
            supplied: 4,
            maximum: 2
        })
    ));
}

#[test]
fn rational_sqrt_bracket_is_outward() {
    let squared = rational(2, 1);
    let mut budget = WorkBudget::new(0, 0, 32, 0);
    let interval = tempo::RationalInterval::point(squared);
    let bracket = interval
        .sqrt_bracket(16, limits(), &mut budget)
        .expect("sqrt bracket");
    assert!(
        bracket
            .lower
            .checked_mul(&bracket.lower, limits())
            .expect("lower square")
            <= rational(2, 1)
    );
    assert!(
        bracket
            .upper
            .checked_mul(&bracket.upper, limits())
            .expect("upper square")
            >= rational(2, 1)
    );
}

#[test]
fn interval_division_refuses_zero_and_square_root_rejects_negative() {
    let numerator = tempo::RationalInterval::point(rational(1, 1));
    let divisor = tempo::RationalInterval::new(rational(-1, 1), rational(1, 1))
        .expect("ordered divisor interval");
    assert_eq!(
        numerator.checked_div(&divisor, limits()).unwrap_err(),
        tempo::IntervalError::DivisionByZeroInterval
    );
    let negative = tempo::RationalInterval::point(rational(-1, 1));
    let mut budget = WorkBudget::new(0, 0, 10, 0);
    assert_eq!(
        negative.sqrt_bracket(4, limits(), &mut budget).unwrap_err(),
        tempo::IntervalError::NegativeSquareRoot
    );
}
