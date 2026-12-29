# SPDX-License-Identifier: CC0-1.0

# Device tuning is deliberately external.

ipa_name = 'ipa_camss'

# The QCIP serializer is shared with the pipeline handler's fixed fallback.
camss_ipa_sources = files([
    'camss.cpp',
    'camss_3a.cpp',
    'stock3a_client.cpp',
    'tintless_client.cpp',
    '../../libcamera/pipeline/camss/camss_isp.cpp',
])

camss_isp_includes = include_directories('../../libcamera/pipeline/camss')

mod = shared_module(ipa_name,
                    camss_ipa_sources,
                    name_prefix : '',
                    include_directories : [ipa_includes, libipa_includes,
                                           camss_isp_includes, camss_ipe_includes],
                    dependencies : libcamera_private,
                    link_with : [libipa, camss_ipe],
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
