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

if pipelines.contains('camss') and ipa_modules.contains('camss')
    exe = executable('camss-gatm',
                     ['camss-gatm.cpp', '../../src/ipa/camss/google_gatm.cpp'],
                     dependencies : libcamera_private,
                     link_with : [test_libraries],
                     cpp_args : ['-ffp-contract=off'],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/ipa/camss')])
    test('camss-gatm', exe, suite : 'ipa')

    exe = executable('camss-face-ae',
                     ['camss-face-ae.cpp', '../../src/ipa/camss/google_ae.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-face-ae', exe, suite : 'ipa')
    exe = executable('camss-google-ae-limit',
                     ['camss-google-ae-limit.cpp', '../../src/ipa/camss/google_ae.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-google-ae-limit', exe, suite : 'ipa')
    exe = executable('camss-motion',
                     ['camss-motion.cpp', '../../src/ipa/camss/google_ae.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-motion', exe, suite : 'ipa')
    exe = executable('camss-expo',
                     ['camss-expo.cpp', '../../src/ipa/camss/google_ae.cpp',
                      '../../src/ipa/camss/google_awb.cpp',
                      '../../src/ipa/camss/google_ghawb.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-expo', exe, suite : 'ipa', timeout : 120)
    exe = executable('camss-google-af',
                     ['camss-google-af.cpp', '../../src/ipa/camss/google_af.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-google-af', exe, suite : 'ipa')
    exe = executable('camss-stock-af',
                     ['camss-stock-af.cpp', '../../src/ipa/camss/camss_3a.cpp',
                      '../../src/ipa/camss/camss_stock_af.cpp',
                      '../../src/ipa/camss/google_af.cpp',
                      '../../src/ipa/camss/google_pdaf.cpp'],
                     dependencies : [libcamera_private, libipa_dep],
                     link_with : [test_libraries],
                     cpp_args : ['-O2'],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/ipa/camss'),
                                            include_directories('../../src/libcamera/pipeline/camss')])
    test('camss-stock-af', exe, suite : 'ipa', timeout : 60)
    exe = executable('camss-google-ae-render',
                     ['camss-google-ae-render.cpp', '../../src/ipa/camss/google_ae.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-google-ae-render', exe, suite : 'ipa')
    exe = executable('camss-zoom-ae',
                     ['camss-zoom-ae.cpp', '../../src/ipa/camss/google_ae.cpp'],
                     cpp_args : ['-O2'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-zoom-ae', exe, suite : 'ipa', timeout : 120)

    exe = executable('camss-trace',
                     ['camss-trace.cpp', '../../src/ipa/camss/camss_trace.cpp'],
                     dependencies : libcamera_private,
                     link_with : [test_libraries],
                     include_directories : [test_includes_internal,
                                            include_directories('../../src/ipa/camss')])
    test('camss-trace', exe, suite : 'ipa')

    exe = executable('camss-state', 'camss-state.cpp',
                     dependencies : libcamera_private,
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-state', exe, suite : 'ipa')

    exe = executable('camss-dysco',
                     ['camss-dysco.cpp', '../../src/ipa/camss/google_dysco.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-dysco', exe, suite : 'ipa')

    exe = executable('camss-face-awb',
                     ['camss-face-awb.cpp', '../../src/ipa/camss/google_awb.cpp',
                      '../../src/ipa/camss/google_ghawb.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-face-awb', exe, suite : 'ipa')

    exe = executable('camss-pdaf',
                     ['camss-pdaf.cpp', '../../src/ipa/camss/google_pdaf.cpp'],
                     include_directories : [include_directories('../../src/ipa/camss')])
    test('camss-pdaf', exe, suite : 'ipa')
endif
