#!/bin/sh
# Publish the browser duck (web/dist, from scripts/web-build.sh) on GitHub Pages: a commit on this
# repo's gh-pages branch, which Pages serves at https://<owner>.github.io/duck-sim/ (turned on here
# the first time). Never Pollen's OS image: the ?os page asks each visitor for their own copy.
#   SBC_EMU=../sbc-emu sh scripts/web-build.sh && sh scripts/web-publish.sh
# It publishes builds of pushed commits only (duck-sim's and sbc-emu's, from web/dist/build.json),
# and nothing of this machine's: no symbolic link, no path under $HOME, not the git email.
set -e
cd "$(dirname "$0")/.."
DIST=web/dist
SBC="${SBC_EMU:-$(cd .. && pwd)/sbc-emu}"
fail() { echo "web-publish: $*" >&2; exit 1; }
[ -f "$DIST/build.json" ] || fail "no $DIST/build.json: run scripts/web-build.sh"
field() { node -p "JSON.parse(require('fs').readFileSync('$DIST/build.json', 'utf8'))['$1']"; }
[ "$(field duck_sim_dirty)" = false ] && [ "$(field sbc_emu_dirty)" = false ] ||
  fail "the build has uncommitted changes (duck-sim or sbc-emu): commit, then build again"
DS=$(field duck_sim); SE=$(field sbc_emu)
git fetch -q origin
git branch -r --contains "$DS" | grep -q "origin/main" || fail "duck-sim $DS is not on origin/main: push it first"
git -C "$SBC" fetch -q origin
[ -n "$(git -C "$SBC" branch -r --contains "$SE")" ] || fail "sbc-emu $SE is not pushed to its origin"

T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
REMOTE=$(git remote get-url origin)
if git ls-remote --exit-code --heads origin gh-pages >/dev/null 2>&1; then
  git clone -q --depth 1 --branch gh-pages "$REMOTE" "$T/site"
else
  git init -q -b gh-pages "$T/site" && git -C "$T/site" remote add origin "$REMOTE"
fi
find "$T/site" -mindepth 1 -maxdepth 1 ! -name .git -exec rm -rf {} +
rsync -a --exclude image.wic "$DIST/" "$T/site/"
touch "$T/site/.nojekyll"   # served as files: no Jekyll

# nothing of this machine's
LINKS=$(find "$T/site" -path "$T/site/.git" -prune -o -type l -print)
[ -z "$LINKS" ] || fail "a symbolic link in the site: $LINKS"
EMAIL=$(git config user.email || true)
for f in $(find "$T/site" -path "$T/site/.git" -prune -o -type f -print); do
  case "$f" in *.gz) read_() { gunzip -c "$f"; } ;; *) read_() { cat "$f"; } ;; esac
  if read_ | LC_ALL=C grep -a -q -F "$HOME"; then fail "${f#$T/site/} names a path under \$HOME"; fi
  if [ -n "$EMAIL" ] && read_ | LC_ALL=C grep -a -q -F "$EMAIL"; then fail "${f#$T/site/} holds the git email"; fi
  [ "$(wc -c < "$f")" -lt 100000000 ] || fail "${f#$T/site/} is over GitHub's 100 MB a file"
done

git -C "$T/site" add -A
if git -C "$T/site" diff --cached --quiet; then
  echo "web-publish: the site is already this build"
else
  git -C "$T/site" commit -q -m "The browser duck: duck-sim $DS, sbc-emu $SE"
  git -C "$T/site" push -q origin gh-pages
  echo "web-publish: pushed gh-pages: $(git -C "$T/site" ls-files | wc -l | tr -d ' ') files, $(git -C "$T/site" ls-files -z | (cd "$T/site" && xargs -0 cat) | wc -c | awk '{printf "%.0f MB", $1 / 1e6}')"
fi
REPO=$(gh repo view --json nameWithOwner -q .nameWithOwner)
if ! gh api "repos/$REPO/pages" >/dev/null 2>&1; then
  gh api -X POST "repos/$REPO/pages" -f "source[branch]=gh-pages" -f "source[path]=/" >/dev/null
  echo "web-publish: GitHub Pages turned on, from gh-pages"
fi
echo "web-publish: $(gh api "repos/$REPO/pages" -q .html_url) (Pages takes a minute or two to deploy)"
