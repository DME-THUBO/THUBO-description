# THUBO robot descriptions

This repository stores robot model-description snapshots as ordinary directories. Each model keeps its own XML, meshes, scripts, and validation notes together.

## Models

- `I_35/` — original reference description; frozen snapshot, no planned edits.
- `I_36_phh/` — actively evolving I36 engineering prototype. Keep changes in this folder and review them in pull requests.

The current I36 Yaw–Pitch–Roll prototype is for engineering inspection only. Its sampled inward-roll footplate interference means it is not cleared for fabrication or deployment. See `I_36_phh/README.md` before use.

## Clone

```bash
git clone https://github.com/DME-THUBO/THUBO-description.git
```

No submodules are used; both model folders are included directly in this repository.
