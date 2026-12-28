#!/usr/bin/env bash
# List handoff candidates without staging, cleaning or changing any checkout.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
show_designs() {
	if [[ "${1:-}" == "--full" ]]; then
		sed 's/^/!! /'
	else
		awk -F/ '{ print $1 (NF > 1 ? "/" $2 : "") }' | sort | uniq -c | sed 's/^/!! /'
	fi
}

git fetch --prune origin
git rev-parse --verify origin/Development1

printf '\nWorktrees, pending changes and ignored design files\n'
git worktree list --porcelain -z | while IFS= read -r -d '' field; do
	[[ "$field" == "worktree "* ]] || continue
	path=${field#worktree }
	printf '\n%s\n' "$path"
	if [[ ! -d "$path" ]]; then
		printf 'Unavailable worktree\n'
		continue
	fi
	git -C "$path" status --short --branch --untracked-files=all
	# Ignored output folders can hold the only copy of a design.
	git -C "$path" ls-files --others --ignored --exclude-standard -- \
		'*.FCStd' '*.step' '*.STEP' '*.stp' '*.stl' '*.3mf' '*.dxf' \
		'*.kicad_pcb' '*.kicad_sch' '*.kicad_pro' | show_designs "${1:-}"
done
printf '\nBranches outside origin/Development1 ancestry (check squash merges)\n'
git for-each-ref --no-merged=origin/Development1 --format='%(refname:short) %(objectname:short) %(subject)' refs/heads refs/remotes/origin
printf '\nStashes\n'
git stash list
printf '\nOpen PRs on all bases\n'
gh pr list --state open --limit 1000 --json number,baseRefName,headRefName,isDraft,mergeStateStatus,updatedAt,url \
	--jq '.[] | [.url, .headRefName, "->", .baseRefName, (if .isDraft then "DRAFT" else .mergeStateStatus end), .updatedAt] | @tsv'
printf '\nHigh priority issues\n'
gh issue list --state open --label 'priority: high' --limit 1000
