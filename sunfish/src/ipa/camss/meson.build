# SPDX-License-Identifier: CC0-1.0

# Device tuning is deliberately external.

ipa_name = 'ipa_camss'

# The QCIP serializer is shared with the pipeline handler's fixed fallback.
camss_ipa_sources = files([
    'camss.cpp',
    'camss_3a.cpp',
    'camss_stock_af.cpp',
    'camss_trace.cpp',
    'google_ae.cpp',
    'google_af.cpp',
    'google_awb.cpp',
    'google_dysco.cpp',
    'google_ghawb.cpp',
    'google_pdaf.cpp',
    '../../libcamera/pipeline/camss/camss_isp.cpp',
])

camss_isp_includes = include_directories('../../libcamera/pipeline/camss')

# gATM is float32-exact to the stock code: no fused multiply-add anywhere in it.
google_gatm_lib = static_library('google_gatm', 'google_gatm.cpp',
                                 cpp_args : ['-ffp-contract=off'])

mod = shared_module(ipa_name,
                    camss_ipa_sources,
                    name_prefix : '',
                    include_directories : [ipa_includes, libipa_includes,
                                           camss_isp_includes],
                    dependencies : libcamera_private,
                    link_with : [libipa, google_gatm_lib],
                    install : true,
                    install_dir : ipa_install_dir)

if ipa_sign_module
    custom_target(ipa_name + '.so.sign',
                  input : mod,
                  output : ipa_name + '.so.sign',
                  command : [ipa_sign, ipa_priv_key, '@INPUT@', '@OUTPUT@'],
                  install : false,
                  build_by_default : true)
endif

ipa_names += ipa_name
