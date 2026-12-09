#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${BUILD_DIR:-"$ROOT_DIR/build"}"
MAX_SENSING_RADIUS="${MAX_SENSING_RADIUS:-${MAX_RADIUS:-8}}"
TEMP_OUTPUT="$(mktemp)"
BASELINE_OUTPUT="$(mktemp)"
MATRIX_OUTPUT="$(mktemp "$ROOT_DIR/.benchmark-matrix.XXXXXX")"
trap 'rm -f "$TEMP_OUTPUT" "$BASELINE_OUTPUT" "$MATRIX_OUTPUT"' EXIT

usage() {
    cat <<'EOF'
Usage: ./run_benchmark.sh [MODE]

Modes:
  standard              Generate the nine standard CSVs and fill missing dmar_le rows (default).
  capacity-spread       Generate 3 capacity-profile CSVs at alpha=0.5.
  capacity-alpha-matrix Generate 3 capacity-profile CSVs at alpha=0, 0.5, and 1.
  all                   Run standard, capacity-spread, and capacity-alpha-matrix.

Environment:
  BUILD_DIR, INSTANCES, RUNS, MAX_ROUNDS, MAX_SENSING_RADIUS
EOF
}

build_benchmark() {
    cmake -S "$ROOT_DIR" -B "$BUILD_DIR"
    cmake --build "$BUILD_DIR" --target dmar_benchmark --parallel 2
}

append_dmar_le() {
    local instances="${INSTANCES:-5}"
    local runs="${RUNS:-3}"
    local max_rounds="${MAX_ROUNDS:-5000}"
    local expected_rows=$((instances * runs * 3 * MAX_SENSING_RADIUS))
    local alphas=(0.25 0.5 0.75)

    for side in 10 20 30; do
        local missing=0
        for alpha in "${alphas[@]}"; do
            local output="$ROOT_DIR/benchmark-${side}x${side}-alpha-${alpha}.csv"
            if [[ ! -f "$output" ]]; then
                echo "Missing benchmark file: $output" >&2
                return 1
            fi
            local count
            count="$(awk -F, '$1 == "dmar_le" { count++ } END { print count + 0 }' "$output")"
            if [[ "$count" -gt "$expected_rows" ]]; then
                echo "Too many dmar_le rows in $output: $count (expected $expected_rows)" >&2
                return 1
            fi
            if [[ "$count" -lt "$expected_rows" ]]; then
                missing=1
                if ! awk -F, 'NR == 1 { for (i = 1; i <= NF; ++i) if ($i == "planning_epochs") exit 0; exit 1 }' \
                    "$output"; then
                    echo "Outdated benchmark schema in $output." >&2
                    echo "Regenerate the standard data with: ./run_benchmark.sh standard" >&2
                    return 1
                fi
            fi
        done

        if [[ "$missing" -eq 0 ]]; then
            echo "dmar_le already complete for side $side; skipping." >&2
            continue
        fi

        echo "Generating dmar_le rows for side $side." >&2
        "$BUILD_DIR/dmar_benchmark" \
            "$side" "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
            0.25 1 0 0 0 0 -1 0 3 -1 "$side" > "$TEMP_OUTPUT"

        local generated_header
        generated_header="$(head -n 1 "$TEMP_OUTPUT")"
        for alpha in "${alphas[@]}"; do
            local output="$ROOT_DIR/benchmark-${side}x${side}-alpha-${alpha}.csv"
            if [[ "$(head -n 1 "$output")" != "$generated_header" ]]; then
                echo "Incompatible benchmark schema in $output." >&2
                echo "Regenerate the standard data with: ./run_benchmark.sh standard" >&2
                return 1
            fi
        done

        for alpha in "${alphas[@]}"; do
            local output="$ROOT_DIR/benchmark-${side}x${side}-alpha-${alpha}.csv"
            local count
            count="$(awk -F, '$1 == "dmar_le" { count++ } END { print count + 0 }' "$output")"
            if [[ "$count" -eq "$expected_rows" ]]; then
                echo "  $output already complete; skipping." >&2
                continue
            fi
            local alpha_column
            alpha_column="$(awk -F, '{for (i = 1; i <= NF; ++i) if ($i == "alpha") {print i; exit}}' "$output")"
            if [[ -z "$alpha_column" ]]; then
                echo "No alpha column in $output." >&2
                return 1
            fi
            awk -F, -v OFS=, -v side="$side" -v alpha="$alpha" -v alpha_column="$alpha_column" \
                'NR > 1 && $1 == "dmar_le" && $2 == side {$alpha_column = alpha; print}' \
                "$TEMP_OUTPUT" >> "$output"
            count="$(awk -F, '$1 == "dmar_le" { count++ } END { print count + 0 }' "$output")"
            if [[ "$count" -ne "$expected_rows" ]]; then
                echo "Unexpected dmar_le row count in $output: $count (expected $expected_rows)" >&2
                return 1
            fi
        done
    done
    echo "dmar_le rows are complete." >&2
}

run_standard() {
    local instances="${INSTANCES:-5}"
    local runs="${RUNS:-3}"
    local max_rounds="${MAX_ROUNDS:-5000}"

    for side in 10 20 30; do
        "$BUILD_DIR/dmar_benchmark" \
            "$side" "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
            0.25 1 0 0 0 0 -1 0 2 -1 "$side" > "$TEMP_OUTPUT"
        awk -F, -v side="$side" 'NR == 1 || $2 == side' \
            "$TEMP_OUTPUT" > "$BASELINE_OUTPUT"

        for alpha in 0.25 0.5 0.75; do
            local output="$ROOT_DIR/benchmark-${side}x${side}-alpha-${alpha}.csv"
            echo "Writing $output" >&2
            awk -F, -v OFS=, -v alpha="$alpha" \
                'NR == 1 {for (i = 1; i <= NF; ++i) if ($i == "alpha") alpha_column = i; print; next} {$alpha_column = alpha; print}' \
                "$BASELINE_OUTPUT" > "$output"
            "$BUILD_DIR/dmar_benchmark" \
                "$side" "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
                "$alpha" 1 0 0 0 0 -1 0 1 -1 "$side" > "$TEMP_OUTPUT"
            awk -F, -v side="$side" 'NR > 1 && $2 == side' "$TEMP_OUTPUT" >> "$output"
        done
    done

    append_dmar_le
    echo "Standard benchmark complete." >&2
}

run_capacity_spread() {
    local instances="${INSTANCES:-10}"
    local runs="${RUNS:-3}"
    local max_rounds="${MAX_ROUNDS:-5000}"

    for profile in 1 2 3; do
        local label
        case "$profile" in
            1) label="heterogeneous" ;;
            2) label="moderate-spread" ;;
            3) label="high-spread" ;;
        esac

        local output="$ROOT_DIR/benchmark-30x30-${label}-5-tasks-per-agent-10-agents-dmar-le-ca.csv"
        "$BUILD_DIR/dmar_benchmark" \
            30 "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
            0.5 1 0 0 0 0 -1 0 4 5 30 10 "$profile" > "$output"
        echo "Wrote $output" >&2
    done
}

run_capacity_alpha_matrix() {
    local instances="${INSTANCES:-10}"
    local runs="${RUNS:-3}"
    local max_rounds="${MAX_ROUNDS:-5000}"

    for profile in 1 2 3; do
        local label
        case "$profile" in
            1) label="heterogeneous" ;;
            2) label="moderate-spread" ;;
            3) label="high-spread" ;;
        esac

        local output="$ROOT_DIR/benchmark-30x30-${label}-capacity-alpha-matrix-5-tasks-per-agent-10-agents-dmar-le-ca.csv"
        : > "$MATRIX_OUTPUT"
        "$BUILD_DIR/dmar_benchmark" \
            30 "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
            0 1 0 0 0 0 -1 0 3 5 30 10 "$profile" > "$TEMP_OUTPUT"
        awk -F, -v side=30 'NR == 1 || $2 == side' \
            "$TEMP_OUTPUT" > "$BASELINE_OUTPUT"

        local baseline_header
        baseline_header="$(head -n 1 "$BASELINE_OUTPUT")"
        for alpha in 0 0.5 1; do
            "$BUILD_DIR/dmar_benchmark" \
                30 "$instances" "$runs" "$max_rounds" "$MAX_SENSING_RADIUS" \
                "$alpha" 1 0 0 0 0 -1 0 1 5 30 10 "$profile" > "$TEMP_OUTPUT"
            if [[ "$(head -n 1 "$TEMP_OUTPUT")" != "$baseline_header" ]]; then
                echo "Incompatible benchmark schema for capacity profile $label." >&2
                return 1
            fi

            if [[ "$alpha" == "0" ]]; then
                awk -F, -v OFS=, -v alpha="$alpha" \
                    'NR == 1 {for (i = 1; i <= NF; ++i) if ($i == "alpha") alpha_column = i; print; next} {$alpha_column = alpha; print}' \
                    "$BASELINE_OUTPUT" > "$MATRIX_OUTPUT"
            else
                awk -F, -v OFS=, -v alpha="$alpha" \
                    'NR == 1 {for (i = 1; i <= NF; ++i) if ($i == "alpha") alpha_column = i; next} {$alpha_column = alpha; print}' \
                    "$BASELINE_OUTPUT" >> "$MATRIX_OUTPUT"
            fi
            awk -F, -v side=30 'NR > 1 && $2 == side' "$TEMP_OUTPUT" >> "$MATRIX_OUTPUT"
        done
        mv "$MATRIX_OUTPUT" "$output"
        MATRIX_OUTPUT="$(mktemp "$ROOT_DIR/.benchmark-matrix.XXXXXX")"
        echo "Wrote $output" >&2
    done
}

mode="${1:-standard}"
if [[ "$#" -gt 1 ]]; then
    usage >&2
    exit 2
fi

case "$mode" in
    -h|--help|help)
        usage
        exit 0
        ;;
    standard|capacity-spread|capacity-alpha-matrix|all)
        build_benchmark
        ;;
    *)
        echo "Unknown mode: $mode" >&2
        usage >&2
        exit 2
        ;;
esac

case "$mode" in
    standard)
        run_standard
        ;;
    capacity-spread)
        run_capacity_spread
        ;;
    capacity-alpha-matrix)
        run_capacity_alpha_matrix
        ;;
    all)
        run_standard
        run_capacity_spread
        run_capacity_alpha_matrix
        ;;
esac
