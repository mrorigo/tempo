use num_bigint::BigInt;
use tempo::{
    BudgetKind, FrameId, LengthUnit, NumericLimits, Rational, TickScale, WorkBudget, WorkError,
};

fn limits() -> NumericLimits {
    NumericLimits::spec_default()
}

#[test]
fn rational_values_are_reduced_with_positive_denominators() {
    let value = Rational::new(BigInt::from(6), BigInt::from(-8), limits()).expect("valid rational");
    assert_eq!(value.canonical_string(), "-3/4");

    let zero = Rational::new(BigInt::from(0), BigInt::from(-9), limits()).expect("valid zero");
    assert_eq!(zero.canonical_string(), "0/1");
}

#[test]
fn rational_arithmetic_checks_result_limits() {
    let value = Rational::new(BigInt::from(1), BigInt::from(3), limits()).expect("valid rational");
    let sum = value.checked_add(&value, limits()).expect("bounded sum");
    assert_eq!(sum.canonical_string(), "2/3");

    let strict = NumericLimits {
        max_input_component_bits: 2,
        max_intermediate_component_bits: 2,
        max_raw_component_bits: 4,
    };
    let large =
        Rational::new(BigInt::from(3), BigInt::from(1), strict).expect("input fits two bits");
    assert!(large.checked_mul(&large, strict).is_err());
}

#[test]
fn tick_scale_and_frame_reject_invalid_values() {
    assert!(TickScale::new(BigInt::from(0), BigInt::from(1), limits()).is_err());
    assert!(TickScale::new(BigInt::from(1), BigInt::from(0), limits()).is_err());
    assert!(FrameId::new(String::from("  ")).is_err());

    let frame = FrameId::new(String::from("warehouse/map")).expect("nonempty frame");
    assert_eq!(frame.as_str(), "warehouse/map");
    let scale =
        TickScale::new(BigInt::from(1), BigInt::from(10), limits()).expect("positive tick scale");
    assert_eq!(scale.seconds_per_tick().canonical_string(), "1/10");
    assert_eq!(LengthUnit::Meter, LengthUnit::Meter);
}

#[test]
fn work_budget_is_bounded_and_zero_means_no_work() {
    let mut budget = WorkBudget::new(1, 0, 2, 0);
    assert_eq!(budget.charge(BudgetKind::Arithmetic), Ok(()));
    assert_eq!(
        budget.charge(BudgetKind::Arithmetic),
        Err(WorkError::Exhausted(BudgetKind::Arithmetic))
    );
    assert_eq!(
        budget.charge(BudgetKind::Subdivision),
        Err(WorkError::Exhausted(BudgetKind::Subdivision))
    );
    assert_eq!(budget.usage(), [1, 0, 0, 0]);
}

#[test]
fn deterministic_rational_operation_oracle() {
    let numeric_limits = limits();
    let mut state = 0x7d31_9ac5_u64;
    for _ in 0..10_000 {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        let a = (state as i32 % 20_001) as i64;
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        let b = ((state as i32 % 20_001) as i64).max(1);
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        let c = (state as i32 % 20_001) as i64;
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        let d = ((state as i32 % 20_001) as i64).max(1);
        let left = Rational::new(a.into(), b.into(), numeric_limits).expect("bounded left");
        let right = Rational::new(c.into(), d.into(), numeric_limits).expect("bounded right");
        let product_left = left
            .checked_mul(&right, numeric_limits)
            .expect("bounded product");
        let product_right =
            Rational::new((a * c).into(), (b * d).into(), numeric_limits).expect("oracle product");
        assert_eq!(product_left, product_right);
        let sum_left = left
            .checked_add(&right, numeric_limits)
            .expect("bounded sum");
        let sum_right = Rational::new((a * d + c * b).into(), (b * d).into(), numeric_limits)
            .expect("oracle sum");
        assert_eq!(sum_left, sum_right);
        if c != 0 {
            let quotient_left = left
                .checked_div(&right, numeric_limits)
                .expect("bounded quotient");
            let quotient_right = Rational::new((a * d).into(), (b * c).into(), numeric_limits)
                .expect("oracle quotient");
            assert_eq!(quotient_left, quotient_right);
        }
    }
}
