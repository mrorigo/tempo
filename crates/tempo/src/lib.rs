// Rust guideline compliant 2026-12-26
#![no_std]
#![forbid(unsafe_code)]

extern crate alloc;

mod scalar;
mod units;
mod work;

pub use scalar::{NumericLimits, Rational, ScalarError};
pub use units::{FrameId, LengthUnit, TickScale, UnitError};
pub use work::{BudgetKind, WorkBudget, WorkError};
