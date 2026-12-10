#!/usr/bin/env bash
# Download the official WRO 2027 FE Smart Warehouse documents and extract the text with page markers.
# Usage: bash tools/fetch_official_docs.sh   (needs internet access to wro-association.org)
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p docs/official
urls=(
  "https://wro-association.org/wp-content/uploads/WRO-2027-Future-Engineers-General-Rules.pdf"
  "https://wro-association.org/wp-content/uploads/WRO-2027-Future-Engineers-Game-Rules.pdf"
  "https://link.wro-association.org/WRO-2027-FE-Smart-Warehouse-Game-Mat.pdf"
  "https://wro-association.org/wp-content/uploads/WRO-2027-FE-Smart-Warehouse-Dot-Cards.pdf"
  "https://wro-association.org/wp-content/uploads/WRO-2027-FE-Documentation-Rubric.pdf"
)
for u in "${urls[@]}"; do
  f="docs/official/$(basename "$u")"
  echo "-> $f"; curl -fsSL -o "$f" "$u"
  # one text file per PDF, with "=== page N ===" markers for easy citation
  n=$(pdfinfo "$f" | awk '/^Pages:/{print $2}')
  : > "${f%.pdf}.txt"
  for ((p=1; p<=n; p++)); do
    echo "=== page $p ===" >> "${f%.pdf}.txt"
    pdftotext -layout -f "$p" -l "$p" "$f" - >> "${f%.pdf}.txt"
  done
done
echo "Done. Now complete every [TO FILL] in docs/01_rules_summary.md with (GR/GaR p. N) citations."
