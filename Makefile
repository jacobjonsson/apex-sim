# Short commands (APE-177). GNU make is not part of Git for Windows:
# `choco install make`, or use the Cargo alias these call (`cargo drive`).

.PHONY: drive

# make drive [ARGS="--gain 0.35"]: the sim from its front end (`drive menu`).
drive:
	cargo drive $(ARGS)
