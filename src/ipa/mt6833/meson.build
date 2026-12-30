# SPDX-License-Identifier: CC0-1.0

subdir('algorithms')
subdir('data')

ipa_name = 'ipa_mt6833'

mt6833_ipa_sources = files([
    'metering.cpp',
    'module_data.cpp',
    'mt6833.cpp',
    'phase.cpp',
    'tone_curves.cpp',
])

mt6833_ipa_sources += mt6833_ipa_algorithms

mod = shared_module(ipa_name,
                    mt6833_ipa_sources,
                    name_prefix : '',
                    include_directories : [ipa_includes, libipa_includes],
                    dependencies : libcamera_private,
                    link_with : libipa,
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
