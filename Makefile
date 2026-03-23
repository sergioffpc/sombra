# ─── Project ──────────────────────────────────────────────────────────
NAME        = $(shell cargo metadata --no-deps --format-version 1 \
              | grep -o '"name":"[^"]*"' | head -1 | cut -d'"' -f4)
PROFILE_BIN = target/release/$(NAME)

# ─── Environment ──────────────────────────────────────────────────────
RELEASE_ENV ?= RUST_LOG=info
PROFILE_ENV  = RAYON_NUM_THREADS=1 RUST_LOG=error

# ─── Build ────────────────────────────────────────────────────────────
.PHONY: build release run clean

build:
	cargo build

release:
	cargo build --release

run:
	$(RELEASE_ENV) cargo run --release

clean:
	cargo clean
	rm -f *.exr perf.*

# ─── Quality ──────────────────────────────────────────────────────────
.PHONY: test check clippy fmt fmt-check lint all

test:
	cargo test

check:
	cargo check

clippy:
	cargo clippy -- -D warnings

fmt:
	cargo fmt

fmt-check:
	cargo fmt -- --check

lint: fmt-check clippy

all: fmt-check clippy test build

# ─── Documentation ────────────────────────────────────────────────────
.PHONY: doc

doc:
	cargo doc --open

# ─── Profiling ────────────────────────────────────────────────────────
.PHONY: profile perf-stat perf-record perf-report

profile: release perf-stat

perf-stat:
	$(PROFILE_ENV) perf stat $(PROFILE_BIN)

perf-record:
	$(PROFILE_ENV) perf record -g --call-graph dwarf $(PROFILE_BIN)

perf-report:
	perf report
