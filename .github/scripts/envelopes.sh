#!/usr/bin/env bash
set -u

prefix=${1:-}
cars=$(cargo --quiet xtask envelope --list)
if [ -z "$cars" ]; then
    echo "::error title=${prefix}envelope::no car has a reference envelope (data/reference/<id>_v<N>.toml)"
    exit 1
fi

worst=0
for car in $cars; do
    DETAILS_MD="out/envelope/$car/envelope.md" bash .github/scripts/check.sh "${prefix}${car} envelope" "out/envelope/$car/result.json" -- cargo xtask envelope --car "$car"
    code=$?
    if [ "$code" -ne 0 ] && [ "$code" -ne 3 ]; then
        worst=1
    elif [ "$code" -eq 3 ] && [ "$worst" -eq 0 ]; then
        worst=3
    fi
done
exit $worst
