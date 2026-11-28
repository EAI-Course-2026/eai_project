# Agent contract

Read README.md and CONTRIBUTING.md before changing this repository.

- This is the canonical application repository. LeRobot is a pinned dependency; do not edit installed framework files or mutate its upstream repository as part of application maintenance.
- Permanent branches are main and develop. Never delete, reset or force-push them. Use codex/* task branches from develop; normal PRs target develop. Main hotfixes must be merged back into develop.
- Use PRs and the protection policy in .github/repository-policy.json. Reviews are advisory; no CODEOWNER or other-person approval is required. Keep the required CI check and the branch protections. The initial, user-authorized unprotected bootstrap is documented in CONTRIBUTING.md.
- macOS is the only supported platform. Windows and Conda workflows were retired on 2026-11-28 by the owner's decision; do not reintroduce Windows installers, conda environments, CUDA-on-Windows setup or platform-specific CI jobs without a new explicit decision and a restored check.
- Check the exact PR head and the target branch's post-merge SHA. Report local, PR and post-merge CI separately. A green PR is not proof that main/develop's push checks passed.
- Keep root control and environments/training dependency locks separate and consistent. Use uv 0.11.7, Python 3.12 and locked synchronization. Do not create permanent OS/CUDA branches without a concrete maintenance need.
- Run relevant tests and the repository checks described in CONTRIBUTING.md. Complete required CI before merging; retain regression tests for motion leases, stale input, feedback and torque faults.
- Repository maintenance must not open serial ports, enable torque or move hardware. Hardware tests require an authorized hardware task, one process per serial port and explicit motion enable.
- Distinguish software, simulated devices, GPU and real-arm acceptance in documentation. Never expand calibration or motion limits to work around an entry check.
- Do not commit machine-local ports, cameras, paths, credentials, datasets, models or videos. Preserve local artifacts and worktrees until local cleanup is separately authorized.
- Delete temporary branches only after merge, no unique commits, task completion and successful post-merge CI; retain active release branches and branches still in use.
- Update user-facing documentation when behavior or collaboration policy changes. Preserve historical evidence and add corrections when a previous report overstated validation.
- Work from this checkout. Read docs/README.md for authoritative documentation and docs/workspace.md for artifact placement. Use local_artifacts/tmp/<task>/ for scratch files and local_artifacts/worktrees/<task>/ for a necessary temporary checkout. Do not scatter project clones, virtual environments, reports or receipts into /private/tmp or the parent directory. Library/test TemporaryDirectory usage is allowed when automatically cleaned up.
- Put hand-in payloads under deliverables/assignment-NN/YYYY-MM-DD-rNN/ with a source-commit manifest. Keep finalized payloads immutable; create a new revision for edits. Keep earlier packages in the assignment archive. Never regenerate a historical hand-in from today's main.
- Check hashes and archive unique source/drafts/evidence before removing duplicates or temporary checkouts. Keep the active root and training environments. Remove completed scratch directories and local task branches only after the documented checks; write a local cleanup receipt.
- Keep outputs for generated runs, docs for curated shared knowledge, and local_artifacts for private evidence. Trace source commits, producers and hashes before deduplicating; unreferenced or old does not mean disposable. Keep historical failures and source/license records.
