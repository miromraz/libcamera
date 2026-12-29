# SPDX-License-Identifier: CC0-1.0

libcamera_internal_sources += files([
    'camss_still.cpp',
    'simple.cpp',
])

# The parameters must equal the Python oracle byte for byte: no FMA contraction.
camss_bps = static_library('camss_bps', 'camss_bps.cpp',
                           cpp_args : '-ffp-contract=off', pic : true)
libcamera_deps += declare_dependency(link_whole : camss_bps)

executable('a52q-still-replay', ['a52q_still_replay.cpp', 'camss_still.cpp'],
           link_with : camss_bps, install : true)
