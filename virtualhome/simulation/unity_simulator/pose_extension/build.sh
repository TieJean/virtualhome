#!/usr/bin/env bash
set -eu
# Output contains only the two assemblies to overlay on an isolated simulator.
managed=$(realpath "$1")
mkdir -p "$2"
out=$(realpath "$2")
if [[ "$managed" == "$out" ]]; then
  echo "Use a separate simulator copy or overlay output directory." >&2
  exit 1
fi
here=$(dirname "$(realpath "$0")")
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
for project in Runtime/PoseMove Installer/Installer; do
  dotnet build "$here/$project.csproj" --nologo -c Release --artifacts-path "$build" \
    -p:ManagedDir="$managed" -o "$build/out/${project%/*}"
done
cp "$build/out/Runtime/PoseMove.dll" "$out/"
dotnet "$build/out/Installer/Installer.dll" "$managed/Assembly-CSharp.dll" "$out/PoseMove.dll" "$out/Assembly-CSharp.dll"
