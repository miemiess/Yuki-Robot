# License and compliance audit

**Audit baseline:** `origin/main` at `db292aca6dd14d90fd553df10aa142e31bc2d15d` (2026-12-27). This records the checked-out tree; Git history was not rewritten.

## Dependencies and offline assets

- `planner/`, `benchmarks/`, and `tests/` use Python standard-library modules plus imports between this repository's own packages. No third-party Python runtime dependency is declared or required by these directories.
- `simulation/index.html` has no external `http://` or `https://` script or stylesheet references. Its script and stylesheet assets are local or inline.

## License status

- The retained third-party notice is [`licenses/mini-wheel-foot-robot-MIT.txt`](../licenses/mini-wheel-foot-robot-MIT.txt).
- There is no root `LICENSE`. Choosing and adding the repository's root license remains pending the owner's decision; this audit intentionally does not add one.
- MIT and Apache-2.0 are OSI-approved permissive licenses that allow commercial use, meeting the stated NAISC/OSI requirement against commercial-use restrictions. MIT is simpler and consistent with the existing retained notice; Apache-2.0 has a more explicit patent grant and additional notice/attribution requirements. Neither choice is made here.

## Privacy boundary

- A case-sensitive scan of the tracked `origin/main` baseline found zero matches for the historical repository-name marker; that marker is not reproduced in this report.
- A scan for common Windows and Unix user-home absolute-path forms found zero matches.
- A scan for common cloud access-key, GitHub-token, and PEM private-key markers found zero matches. This is a marker-based scan, not a guarantee against every possible secret format.
- Historical commit descriptions and objects are separate from the current working tree. For example, commit `a5a99a7` is titled “Add Micron track README and strip local paths from assets”; its description records removal of local-path metadata from prior assets. That history remains unchanged and is not evidence that the metadata is present in the current tree.

## R4.1 integrity manifest

`hardware/pcb/v2-midsize/2in1-R4.1/SHA256SUMS.txt` contains 25 file entries. All 25 listed files are present and their current SHA-256 digests match the manifest; there are no missing files or mismatches. This confirms consistency with the checked-in manifest, not design approval or physical-board validation.
