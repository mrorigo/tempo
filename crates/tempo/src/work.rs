// Rust guideline compliant 2026-12-26

/// A category of bounded logical work.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BudgetKind {
    /// Exact scalar or polynomial arithmetic operations.
    Arithmetic,
    /// Interval or Bernstein subdivision cells.
    Subdivision,
    /// Square-root refinement steps.
    SqrtRefinement,
    /// Candidate trajectories considered by a generator.
    Candidate,
}

/// Finite caller-controlled limits and checked usage counters.
///
/// A zero limit permits no operations in that category. Counters track completed
/// operations and never wrap. The initial fields cover Stage 0 accounting; later
/// stages may add named categories without changing the existing semantics.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct WorkBudget {
    /// Maximum arithmetic operations.
    pub arithmetic_limit: u64,
    /// Maximum subdivision cells.
    pub subdivision_limit: u64,
    /// Maximum square-root refinement steps.
    pub sqrt_refinement_limit: u64,
    /// Maximum generated candidates.
    pub candidate_limit: u64,
    arithmetic_used: u64,
    subdivision_used: u64,
    sqrt_refinement_used: u64,
    candidate_used: u64,
}

impl WorkBudget {
    /// Creates a budget with explicit finite limits and zero usage.
    #[must_use]
    pub const fn new(
        arithmetic_limit: u64,
        subdivision_limit: u64,
        sqrt_refinement_limit: u64,
        candidate_limit: u64,
    ) -> Self {
        Self {
            arithmetic_limit,
            subdivision_limit,
            sqrt_refinement_limit,
            candidate_limit,
            arithmetic_used: 0,
            subdivision_used: 0,
            sqrt_refinement_used: 0,
            candidate_used: 0,
        }
    }

    /// Charges one completed operation in the selected category.
    ///
    /// # Arguments
    ///
    /// * `kind` - Category to charge.
    ///
    /// # Errors
    ///
    /// Returns [`WorkError::Exhausted`] when the next operation would exceed the
    /// category limit. Returns [`WorkError::CounterOverflow`] if a counter cannot
    /// be incremented.
    pub fn charge(&mut self, kind: BudgetKind) -> Result<(), WorkError> {
        let (used, limit) = match kind {
            BudgetKind::Arithmetic => (&mut self.arithmetic_used, self.arithmetic_limit),
            BudgetKind::Subdivision => (&mut self.subdivision_used, self.subdivision_limit),
            BudgetKind::SqrtRefinement => {
                (&mut self.sqrt_refinement_used, self.sqrt_refinement_limit)
            }
            BudgetKind::Candidate => (&mut self.candidate_used, self.candidate_limit),
        };
        let next = used.checked_add(1).ok_or(WorkError::CounterOverflow)?;
        if next > limit {
            return Err(WorkError::Exhausted(kind));
        }
        *used = next;
        Ok(())
    }

    /// Returns completed operation counts in stable category order.
    #[must_use]
    pub const fn usage(&self) -> [u64; 4] {
        [
            self.arithmetic_used,
            self.subdivision_used,
            self.sqrt_refinement_used,
            self.candidate_used,
        ]
    }
}

/// Errors produced by finite work-budget accounting.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum WorkError {
    /// The next operation would exceed the selected category's limit.
    Exhausted(BudgetKind),
    /// A usage counter reached the integer limit.
    CounterOverflow,
}
