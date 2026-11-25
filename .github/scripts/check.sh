#!/usr/bin/env bash
set -u

title=$1
result=$2
shift 2
if [ "${1:-}" = "--" ]; then
    shift
fi

"$@"
code=$?

case $code in
    0) word=PASS ;;
    3) word="NEEDS REVIEW" ;;
    *) word="FAIL (exit $code)" ;;
esac

summary=${GITHUB_STEP_SUMMARY:-/dev/stdout}
{
    echo "### $title: $word"
    echo
    echo "\`$*\`"
    echo
    echo '```'
    if [ -f "$result" ]; then
        cargo --quiet xtask report "$result" 2>&1 | head -n 300
    else
        echo "no result at $result: the command stopped before writing one (see the step's log)"
    fi
    echo '```'
    if [ -n "${DETAILS_MD:-}" ] && [ -f "$DETAILS_MD" ]; then
        echo
        echo "<details><summary>$DETAILS_MD</summary>"
        echo
        cat "$DETAILS_MD"
        echo
        echo "</details>"
    fi
    echo
} >> "$summary"

case $code in
    0) ;;
    3) echo "::error title=$title: needs review::A governed reference changed or is missing. Not a pass: Jacob approves the change before the PR merges. Details on the run's summary page." ;;
    *) echo "::error title=$title: failed::Exit $code. The run's summary page has the report; the out/ files are in the run's artifacts." ;;
esac
exit $code
