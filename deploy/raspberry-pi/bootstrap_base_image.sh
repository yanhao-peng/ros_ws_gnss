#!/usr/bin/env bash
set -euo pipefail

readonly image_url="https://partner-images.canonical.com/oci/focal/current/ubuntu-focal-oci-arm64-root.tar.gz"
readonly expected_sha256="fcd7f696f7a5f98e60b4e5a71869525ce185c8b3766d77be3388603e3e5083c7"
readonly image_tag="ubuntu:focal-local"

work_dir="$(mktemp -d)"
trap 'rm -rf "${work_dir}"' EXIT
archive="${work_dir}/ubuntu-focal-oci-arm64-root.tar.gz"

curl --fail --location --retry 3 --output "${archive}" "${image_url}"
echo "${expected_sha256}  ${archive}" | sha256sum --check --strict
gzip --decompress --stdout "${archive}" | docker import - "${image_tag}"
docker image inspect "${image_tag}" --format 'Imported {{.RepoTags}} {{.Architecture}}'

