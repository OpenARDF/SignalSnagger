#!/usr/bin/env bash

set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
collector="${1:-}"
mode="${2:-}"

if [[ "$collector" != "Development1" ]]; then
	printf 'ERROR: collector must be Development1\n' >&2
	exit 1
fi
if [[ -n "$mode" && "$mode" != "--promotion" && "$mode" != "--sync" ]]; then
	printf 'ERROR: unsupported mode: %s\n' "$mode" >&2
	exit 1
fi

current_branch="$(git -C "$repo_root" branch --show-current)"
if [[ -z "$current_branch" ]]; then
	printf 'ERROR: branch routing cannot be checked from detached HEAD\n' >&2
	exit 1
fi

main_ref="origin/main"
collector_ref="origin/$collector"

# The Justfile fetches before invoking this script. Always validate against the
# fetched remote tips so a stale local collector cannot pass a routing gate.
for required_ref in "$main_ref" "$collector_ref"; do
	if git -C "$repo_root" show-ref --verify --quiet "refs/remotes/$required_ref"; then
		continue
	fi
	printf 'ERROR: fetched remote branch is unavailable locally: %s\n' "$required_ref" >&2
	exit 1
done

# A linear release rewrites ancestry. Only the dedicated sync may proceed
# until the exact main tip is back in Development1.
if [[ "$mode" != "--sync" ]] && ! git -C "$repo_root" merge-base --is-ancestor "$main_ref" "$collector_ref"; then
	printf 'ERROR: synchronize %s with %s before topic work or promotion\n' "$collector" "$main_ref" >&2
	exit 1
fi

# A release or sync is evidence for the exact committed files.
if [[ -n "$mode" || "$current_branch" == "$collector" ]]; then
	if [[ -n "$(git -C "$repo_root" status --porcelain)" ]]; then
		printf 'ERROR: clean checkout required for %s\n' "$current_branch" >&2
		exit 1
	fi
fi
if [[ "$current_branch" == "main" || "$current_branch" == "Development1-KiCad" ]]; then
	printf 'ERROR: start a topic from Development1\n' >&2
	exit 1
fi

if [[ "$mode" == "--promotion" ]]; then
	if [[ "$current_branch" != "$collector" ]]; then
		printf 'ERROR: promotion preflight must run on %s, not %s\n' \
			"$collector" "$current_branch" >&2
		exit 1
	fi
	if [[ "$(git -C "$repo_root" rev-parse HEAD)" != "$(git -C "$repo_root" rev-parse "$collector_ref")" ]]; then
		printf 'ERROR: local %s does not match %s\n' "$collector" "$collector_ref" >&2
		exit 1
	fi
elif [[ "$mode" == "--sync" ]]; then
	if [[ "$current_branch" == "$collector" ]]; then
		printf 'ERROR: synchronization must run on a focused topic branch, not %s\n' \
			"$current_branch" >&2
		exit 1
	fi
	collector_oid="$(git -C "$repo_root" rev-parse "$collector_ref")"
	main_oid="$(git -C "$repo_root" rev-parse "$main_ref")"
	read -r _ first_parent second_parent extra_parent < <(
		git -C "$repo_root" rev-list --parents -n 1 HEAD
	)
	# Exact parents make the synchronization auditable: no extra topic commits,
	# rebases, or squash-equivalent content can masquerade as baseline ancestry.
	if [[ -n "${extra_parent:-}" || "${first_parent:-}" != "$collector_oid" ||
		"${second_parent:-}" != "$main_oid" ]]; then
		printf 'ERROR: sync HEAD must merge %s first and %s second\n' \
			"$collector_ref" "$main_ref" >&2
		exit 1
	fi
else
	if [[ "$current_branch" == "$collector" ]]; then
		if [[ "$(git -C "$repo_root" rev-parse HEAD)" != "$(git -C "$repo_root" rev-parse "$collector_ref")" ]]; then
			printf 'ERROR: local %s does not match %s\n' "$collector" "$collector_ref" >&2
			exit 1
		fi
	elif ! git -C "$repo_root" merge-base --is-ancestor "$collector_ref" HEAD; then
		printf 'ERROR: %s is not based on %s\n' "$current_branch" "$collector" >&2
		exit 1
	fi
fi

printf 'PASS branch route: %s -> %s%s\n' "$current_branch" "$collector" \
	"${mode:+ (${mode#--})}"
