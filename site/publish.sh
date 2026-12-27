#!/bin/bash
# Builds the bench docs and publishes them to GitHub Pages (the gh-pages branch).
set -euo pipefail
cd "$(dirname "$0")"
[ -d node_modules ] || npm ci
npm run build
out="$(mktemp -d)"
trap 'rm -rf "$out"' EXIT
cp -R .vitepress/dist/. "$out"
touch "$out/.nojekyll"
source="$(git rev-parse --short HEAD)"
url="$(git remote get-url origin)"
git -C "$out" init -q -b gh-pages
git -C "$out" config user.name "$(git config user.name)"
git -C "$out" config user.email "$(git config user.email)"
git -C "$out" add -A
git -C "$out" commit -q -m "Publish bench docs from $source"
# gh supplies the login when git has none of its own.
git -C "$out" -c credential.helper='!gh auth git-credential' push -q --force "$url" gh-pages
echo "Published $source"
