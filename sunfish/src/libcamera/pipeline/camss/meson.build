# SPDX-License-Identifier: CC0-1.0

libcamera_internal_sources += files([
    'camss.cpp',
    'camss_bps.cpp',
    'camss_fd.cpp',
    'camss_ipe.cpp',
    'camss_isp.cpp',
    'camss_lrme.cpp',
])

# The payloads must equal the Python reference byte for byte: no fused arithmetic.
camss_bps_params = static_library('camss_bps_params',
                                  ['camss_bps_params.cpp', 'camss_motion.cpp'],
                                  include_directories : libcamera_includes,
                                  cpp_args : '-ffp-contract=off')
libcamera_deps += declare_dependency(link_whole : camss_bps_params)
