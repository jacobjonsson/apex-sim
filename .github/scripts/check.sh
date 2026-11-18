#!/usr/bin/env bash
# One CI check (APE-389): runs a command, then writes its result's report
# (`cargo xtask report RESULT`) to the job's summary page.
#
#   check.sh TITLE RESULT -- COMMAND [ARG ...]
#
# RESULT is the JSON the command writes (out/verify/summary.json,
# out/envelope/result.json, ...). DETAILS_MD, if set, names a Markdown file
# added below the report in a fold (the envelope's metric table).
#
# Exits with the command's code: 0 pass, 1 fail, 3 needs review (a
# reference changed or missing). Needs review is not a pass: the check
# goes red and says so, and only Jacob's OK in chat lets /land merge it.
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
    3) echo "::error title=$title: needs review::A governed reference changed or is missing. Not a pass: Jacob approves the change in chat before /land merges. Details on the run's summary page." ;;
    *) echo "::error title=$title: failed::Exit $code. The run's summary page has the report; the out/ files are in the run's artifacts." ;;
esac
exit $code
