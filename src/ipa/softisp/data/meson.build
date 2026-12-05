# SPDX-License-Identifier: CC0-1.0

conf_files = files([
    'imx363.yaml',
    'imx371.yaml',
    'imx376.yaml',
    'imx519.yaml',
    'ov7251.yaml',
    's5k3t1.yaml',
    's5k5e8.yaml',
    'uncalibrated.yaml',
])

# The install_dir must match the name from the IPAModuleInfo
install_data(conf_files,
             install_dir : ipa_data_dir / 'softisp',
             install_tag : 'runtime')
