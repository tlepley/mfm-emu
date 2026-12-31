# MFMX

The MFMX format specification and its reference C, C++ and Python
implementations are maintained in their own repository, included here as
a git submodule in [ext/mfmx](../ext/mfmx):

- Specification: [ext/mfmx/spec/mfmx-spec.md](../ext/mfmx/spec/mfmx-spec.md)
- Library and tools: [ext/mfmx/README.md](../ext/mfmx/README.md)

Run `git submodule update --init` after cloning (or clone with
`--recurse-submodules`) to fetch it; mfm_read and mfm_util use its C library
to write MFMX files.

## Use in mfm_read / mfm_util

`mfm_read` and `mfm_util` write MFMX instead of a raw image when
`--extracted_data_file` ends with `.mfmx`. For other extensions, the raw
`.img` output is unchanged.

The writer always sets `encoding_type = 1` (MFM). Tracks are listed in
first-seen capture order; sectors of a track are sorted by physical order,
merged over all the reads of the track.
