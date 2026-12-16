# Contributing

Thanks for helping improve Ro-Physics. Bug reports, documentation improvements, reproducible performance findings, and focused code changes are all welcome.

## Before opening an issue

- Search existing issues and pull requests for duplicates.
- For a bug, include the crate version or commit, Rust version, operating system, a minimal reproducer, expected and actual behavior, and relevant logs or backtraces. Mention whether it reproduces with `--all-features`.
- For a feature request, describe the use case, expected API or behavior, and any compatibility or performance trade-offs. For physics changes, include a small scenario or reference result where possible.
- Do not publish security-sensitive details in a public issue; follow [SECURITY.md](SECURITY.md).

Use the [bug report](.github/ISSUE_TEMPLATE/bug_report.yml) or [feature request](.github/ISSUE_TEMPLATE/feature_request.yml) template.

## Development workflow

1. Fork the repository and create a topic branch from the current default branch.
2. Keep changes focused. Add or update tests and documentation for behavior changes.
3. Run the checks below before requesting review.
4. Open a pull request with a concise summary, motivation, test results, and any limitations or follow-up work.

The project is a Cargo workspace. From the repository root, run:

```bash
cargo fmt --all -- --check
cargo check --workspace --all-targets --all-features
cargo test --workspace --all-features
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo doc --workspace --all-features --no-deps
```

If Rust is not installed, see [rustup.rs](https://rustup.rs/). The demo additionally needs a supported window system and graphics backend. Benchmarks are documented in [`crates/ro_physics/benches/README.md`](crates/ro_physics/benches/README.md); avoid drawing conclusions from one noisy run.

## Pull request expectations

- Keep public API changes documented and explain compatibility impact.
- Avoid unrelated formatting churn; `cargo fmt` is the formatting authority.
- Do not claim cross-platform bitwise determinism or universal physical correctness without evidence.
- Include benchmark methodology and machine details when reporting performance changes.
- Be respectful and constructive; all contributors are expected to follow the [Code of Conduct](CODE_OF_CONDUCT.md).
