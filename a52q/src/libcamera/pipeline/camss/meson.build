# SPDX-License-Identifier: CC0-1.0

libcamera_internal_sources += files([
    'camss.cpp',
    'camss_faces.cpp',
    'camss_ipe_preview.cpp',
    'camss_isp.cpp',
    'camss_mfnr.cpp',
    'camss_multiframe.cpp',
])

# The generators of the IPE preview and of the IFE that feeds it; the Python
# they port does unfused arithmetic.
camss_ipe = static_library('camss_ipe',
                           files([
                               'ipe/ife_stock.cpp',
                               'ipe/ipe_anr.cpp',
                               'ipe/ipe_asf.cpp',
                               'ipe/ipe_colour.cpp',
                               'ipe/ipe_controls.cpp',
                               'ipe/ipe_ltm.cpp',
                               'ipe/ipe_motion.cpp',
                               'ipe/ipe_photo.cpp',
                               'ipe/ipe_tf.cpp',
                               'ipe/ipe_video.cpp',
                           ]),
                           include_directories : libcamera_includes,
                           cpp_args : '-ffp-contract=off')
camss_ipe_includes = include_directories('ipe')
libcamera_deps += declare_dependency(link_whole : camss_ipe,
                                     include_directories : camss_ipe_includes)

executable('a52q-mfnr-replay',
           ['a52q_mfnr_replay.cpp', 'camss_mfnr.cpp',
            '../simple/camss_still.cpp', '../simple/camss_bps.cpp'],
           dependencies : libcamera_base_private,
           link_with : [camss_ipe, libcamera_base_lib],
           include_directories : [libcamera_includes, camss_ipe_includes],
           cpp_args : '-ffp-contract=off', install : true)
