project(
	'openhmd', 'c',
	default_options: 'c_std=c99',
	version: '0.3.0',
	meson_version: '>= 0.44',
)
library_version = '0.1.0'


#
# Dependencies
#

hidapi = 'hidapi'
_hidapi = get_option('hidapi')
if host_machine.system() == 'linux'
	if _hidapi == 'hidraw'
		hidapi = 'hidapi-hidraw'
	else
		hidapi = 'hidapi-libusb'
	endif
else
	if _hidapi != 'auto'
		warning('hidapi option ignored on non-Linux systems')
	endif
endif

dep_libm = meson.get_compiler('c').find_library('m', required: false)
# Native dependencies are provided by the system; no implicit network fetches.
dep_hidapi = dependency(hidapi, required: true)
dep_threads = dependency('threads')
dep_libusb = dependency('libusb-1.0', required: true)

deps = [
	dep_libm,
	dep_threads,
	dep_libusb,
	dep_hidapi,
	dependency('libjpeg'),
]


#
# Main lib
#

sources = [
	'src/openhmd.c',
	'src/log-output.c',
	'src/omath.c',
	'src/exponential-filter.c',
	'src/matrices.c',
	'src/unscented.c',
	'src/ukf.c',
]
if host_machine.system() == 'windows'
	sources += 'src/platform-win32.c'
else
	sources += 'src/platform-posix.c'
endif

c_args = ['-DOHMD_NONBLOCK_LOG']
# cv1touch: the pose solver reproduces OpenCV's rounding operation for operation, which
# fused multiply-add contraction would change (MSVC's /fp:precise does not contract)
fp_contract_off = meson.get_compiler('c').first_supported_argument(
	'-ffp-contract=off', '/clang:-ffp-contract=off', '/fp:precise')
if fp_contract_off.length() == 0
	error('no compiler option to disable floating-point contraction')
endif
c_args += fp_contract_off
if host_machine.system() == 'windows'
	# cv1touch: the C library functions are used as on Linux; M_PI from math.h
	c_args += ['-D_CRT_SECURE_NO_WARNINGS', '-D_USE_MATH_DEFINES']
endif

# Internal headers included by linked C/C++ clients use the same bounded assertion path.
publish_c_args = ['-DOHMD_NONBLOCK_ASSERT']

if get_option('default_library') == 'shared'
	if host_machine.system() == 'windows'
		c_args += '-DDLL_EXPORT'
	else
		c_args += '-fvisibility=hidden'
	endif
else
	if host_machine.system() == 'windows'
		c_args += '-DOHMD_STATIC'
		publish_c_args += '-DOHMD_STATIC'
	endif
endif

c_args += ['-DDRIVER_OCULUS_RIFT', '-DHAVE_LIBJPEG']
sources += 'src/drv_oculus_rift/ohmd-jpeg.c'
sources += [
		'src/drv_oculus_rift/rift.c',
		'src/drv_oculus_rift/rift-hmd-radio.c',
		'src/drv_oculus_rift/packet.c',
		'src/drv_oculus_rift/rift-sensor.c',
		'src/drv_oculus_rift/rift-sensor-usb.c',
		'src/drv_oculus_rift/rift-sensor-pose.c',
		'src/drv_oculus_rift/rift-sensor-camera.c',
		'src/drv_oculus_rift/rift-sensor-maths.c',
		'src/drv_oculus_rift/rift-sensor-blobwatch.c',
		'src/drv_oculus_rift/rift-sensor-pose-helper.c',
		'src/drv_oculus_rift/rift-sensor-pose-search.c',
		'src/drv_oculus_rift/sensor/ar0134.c',
		'src/drv_oculus_rift/sensor/esp770u.c',
		'src/drv_oculus_rift/sensor/startup-wait.c',
		'src/drv_oculus_rift/sensor/uvc.c',
		'src/drv_oculus_rift/rift-tracker.c',
		'src/drv_oculus_rift/rift-kalman-6dof.c',
    'src/drv_oculus_rift/correspondence_search.c',
    'src/drv_oculus_rift/led_search.c',
		'src/drv_oculus_rift/ohmd-video.c',
		'src/ext_deps/nxjson.c'
	]

openhmd_lib = library(
	'openhmd',
	sources,
	include_directories: include_directories('./include'),
	c_args: c_args,
	dependencies: deps,
	version: library_version,
)

# Declare openhmd as a dependency so it can be used
# as a meson subproject
openhmd_dep = declare_dependency(
  compile_args: publish_c_args,
  include_directories: include_directories('./include'),
  link_with : openhmd_lib)
