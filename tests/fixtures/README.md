# Test fixtures

Stage 0 reserves this directory for canonical request, trajectory, and proof
fixtures. Add fixtures alongside the stage that defines their schema. Keep
rational values in canonical `n/d` form and include the corresponding
specification vector identifier in each fixture's documentation.

Stage 6 fuzz seeds live in `fuzz/corpus/core_inputs/` and
`fuzz/corpus/cli_request/`. Run the sanitizer-enabled fuzz smoke checks with
`cargo +nightly fuzz run core_inputs -- -runs=1000` and
`TEMPO_CLI_BIN="$PWD/target/debug/tempo" cargo +nightly fuzz run cli_request -- -runs=100`.
The CLI command first requires `cargo build -p tempo-cli --bin tempo`.
