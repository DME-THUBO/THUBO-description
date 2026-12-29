# THUBO description

This repository aggregates two independently versioned model-description repositories as Git submodules. The submodule entries pin exact commits; they do not float with upstream branches.

## Clone

```bash
git clone --recurse-submodules https://github.com/DME-THUBO/THUBO-description.git
```

If the repository was cloned without recursion, initialize the pinned snapshots with:

```bash
git submodule update --init --recursive
```

## Projects

- `I_35` — frozen reference snapshot. Its imported content is not to be revised; after its import PR is merged, the project repository will carry the annotated tag `i35-v1.0.0`.
- `I_36_phh` — actively iterated Yaw–Pitch–Roll prototype. Each logical revision is reviewed in its own repository; update this aggregate repository’s submodule pointer separately after the project change is merged. The current prototype is not cleared for printing or deployment and has sampled inward-roll footplate interference.

Do not use `git submodule update --remote` as an implicit version update. Review and commit any pointer change explicitly in a pull request.
