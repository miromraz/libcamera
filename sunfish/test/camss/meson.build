# SPDX-License-Identifier: CC0-1.0

if not pipelines.contains('camss')
    subdir_done()
endif

exe = executable('camss-isp', 'camss-isp.cpp',
                 dependencies : libcamera_private,
                 link_with : test_libraries,
                 include_directories : [test_includes_internal,
                                        include_directories('../../src/libcamera/pipeline/camss')])

test('camss-isp', exe, suite : 'pipeline')

fixed_exe = executable('camss-fixed-controls', 'camss-fixed-controls.cpp',
                       dependencies : libcamera_private,
                       link_with : test_libraries,
                       include_directories : [test_includes_internal,
                           include_directories('../../src/libcamera/pipeline/camss')])
test('camss-fixed-controls', fixed_exe, suite : 'pipeline')

exposure_exe = executable('camss-exposure-conversion', 'camss-exposure-conversion.cpp',
                          dependencies : libcamera_private,
                          link_with : test_libraries,
                          include_directories : [test_includes_internal,
                              include_directories('../../src/libcamera/pipeline/camss')])
test('camss-exposure-conversion', exposure_exe, suite : 'pipeline')

ipe_exe = executable('camss-ipe', 'camss-ipe.cpp',
                     dependencies : libcamera_private,
                     link_with : test_libraries,
                     include_directories : [test_includes_internal,
                         include_directories('../../src/libcamera/pipeline/camss')])
test('camss-ipe', ipe_exe, suite : 'pipeline')

bps_exe = executable('camss-bps', 'camss-bps.cpp',
                     dependencies : libcamera_private,
                     link_with : [test_libraries, camss_bps_params],
                     include_directories : [test_includes_internal,
                         include_directories('../../src/libcamera/pipeline/camss')])
test('camss-bps', bps_exe, suite : 'pipeline')

raw_side_exe = executable('camss-raw-side', 'camss-raw-side.cpp',
                          dependencies : libcamera_private,
                          link_with : test_libraries,
                          include_directories : [test_includes_internal,
                              include_directories('../../src/libcamera/pipeline/camss')])
test('camss-raw-side', raw_side_exe, suite : 'pipeline')

vblank_exe = executable('camss-vblank-hold', 'camss-vblank-hold.cpp',
                        dependencies : libcamera_private,
                        link_with : test_libraries,
                        include_directories : [test_includes_internal,
                            include_directories('../../src/libcamera/pipeline/camss')])
test('camss-vblank-hold', vblank_exe, suite : 'pipeline')

fd_exe = executable('camss-fd', ['camss-fd.cpp', '../../src/libcamera/pipeline/camss/camss_fd.cpp'],
                    dependencies : libcamera_private,
                    link_args : ['-Wl,--wrap=ioctl'],
                    include_directories : [test_includes_internal,
                        include_directories('../../src/libcamera/pipeline/camss')])
test('camss-fd', fd_exe, suite : 'pipeline')

gyro_exe = executable('camss-gyro', 'camss-gyro.cpp',
                      dependencies : libcamera_private,
                      link_with : test_libraries,
                      include_directories : [test_includes_internal,
                          include_directories('../../src/libcamera/pipeline/camss')])
test('camss-gyro', gyro_exe, suite : 'pipeline')

lrme_exe = executable('camss-lrme', ['camss-lrme.cpp', '../../src/libcamera/pipeline/camss/camss_lrme.cpp'],
                      dependencies : libcamera_private,
                      link_args : ['-Wl,--wrap=ioctl'],
                      include_directories : [test_includes_internal,
                          include_directories('../../src/libcamera/pipeline/camss')])
test('camss-lrme', lrme_exe, suite : 'pipeline')
