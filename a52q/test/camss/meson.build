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

faces_exe = executable('camss-faces', 'camss-faces.cpp',
                       dependencies : libcamera_private,
                       link_with : test_libraries,
                       include_directories : [test_includes_internal,
                           include_directories('../../src/libcamera/pipeline/camss')])
test('camss-faces', faces_exe, suite : 'pipeline')
