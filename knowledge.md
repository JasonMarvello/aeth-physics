Always read and follow these rules before any task.

GLOBAL RULES (apply to every task in this project)
1. Work only inside the current project folder.
2. Work in small steps. Run `cargo build` after each step. Never commit code that does not compile.
3. Never claim something works unless you ran it. Paste real command output in your reports. If something fails, say so.
4. No fake or stubbed implementations presented as done. If a feature is incomplete, list it under "Not done".
5. Only free, open-source dependencies. Pin exact versions in Cargo.toml. Do not add a dependency that the task did not ask for without saying why in your report.
6. Do not guess crate APIs. If unsure, read the docs (`cargo doc`) or the source in the cargo registry folder.
7. Commit after each completed step with a clear message (feat:, fix:, test:, docs:, chore:). Push to origin main. Never force-push, never rewrite history, never commit `target/` or secrets.
8. Do not stop to ask questions unless you are truly blocked. Make a reasonable choice and note it in the report.
9. Every task ends with a REPORT in this format: Summary / Files changed / Commands run with real output / Tests (pass/fail counts) / Not done / Known issues / Decisions I made.
