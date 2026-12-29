# SPDX-License-Identifier: CC0-1.0

subdir('libipa')

ipa_test = [
    {'name': 'ipa_module_test', 'sources': ['ipa_module_test.cpp']},
    {'name': 'ipa_interface_test', 'sources': ['ipa_interface_test.cpp']},
]

foreach test : ipa_test
    exe = executable(test['name'], test['sources'],
                     dependencies : [libcamera_private, libipa_dep],
                     link_with : [test_libraries],
                     include_directories : [test_includes_internal])

    test(test['name'], exe, suite : 'ipa')
endforeach

if pipelines.contains('camss')
    exe = executable('camss-ipe-video', 'camss-ipe-video.cpp',
                     dependencies : [libcamera_private],
                     link_with : [test_libraries, camss_ipe],
                     include_directories : [test_includes_internal, camss_ipe_includes])
    test('camss-ipe-video', exe, suite : 'ipa')

    exe = executable('camss-photo',
                     ['camss-photo.cpp',
                      '../../src/libcamera/pipeline/camss/camss_mfnr.cpp',
                      '../../src/libcamera/pipeline/simple/camss_still.cpp'],
                     dependencies : [libcamera_private],
                     link_with : [test_libraries, camss_ipe, camss_bps],
                     include_directories : [test_includes_internal, camss_ipe_includes])
    test('camss-photo', exe, suite : 'ipa')

    exe = executable('camss-multiframe',
                     ['camss-multiframe.cpp',
                      '../../src/libcamera/pipeline/camss/camss_multiframe.cpp'],
                     dependencies : [libcamera_private],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/libcamera/pipeline/camss')])
    test('camss-multiframe', exe, suite : 'ipa')

    exe = executable('camss-hdr',
                     ['camss-hdr.cpp',
                      '../../src/ipa/camss/stock3a_client.cpp',
                      '../../src/libcamera/pipeline/camss/camss_ipe_preview.cpp',
                      '../../src/libcamera/pipeline/camss/camss_isp.cpp',
                      '../../src/libcamera/pipeline/camss/camss_mfnr.cpp',
                      '../../src/libcamera/pipeline/camss/camss_multiframe.cpp',
                      '../../src/libcamera/pipeline/simple/camss_still.cpp'],
                     dependencies : [libcamera_private, dependency('dl')],
                     link_with : [test_libraries, camss_ipe, camss_bps],
                     cpp_args : ['-fno-access-control'],
                     include_directories : [test_includes_internal, camss_ipe_includes])
    test('camss-hdr', exe, suite : 'ipa', timeout : 600)
    test('camss-enlarge', exe, suite : 'ipa', timeout : 240,
         env : ['CAMSS_TEST_ENLARGE=1'])
    test('camss-front-enlarge', exe, suite : 'ipa', timeout : 240,
         env : ['CAMSS_TEST_FRONT_ENLARGE=1'])

    exe = executable('camss-ipe-preview',
                     ['camss-ipe-preview.cpp',
                      '../../src/libcamera/pipeline/camss/camss_ipe_preview.cpp'],
                     dependencies : [libcamera_private],
                     link_with : [test_libraries, camss_ipe],
                     include_directories : [test_includes_internal, camss_ipe_includes,
                                            include_directories('../../src/libcamera/pipeline/camss')])
    test('camss-ipe-preview', exe, suite : 'ipa')
endif
