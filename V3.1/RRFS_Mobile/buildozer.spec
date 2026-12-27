[app]
title = RRFS Energia
package.name = rrfsenergia
package.domain = org.rrfs
source.dir = .
source.include_exts = py
version = 3.1
requirements = python3,kivy,cryptography,pynacl
orientation = portrait
android.permissions = INTERNET,ACCESS_NETWORK_STATE
android.api = 34
android.minapi = 24
android.archs = arm64-v8a,armeabi-v7a
android.accept_sdk_license = True

[buildozer]
log_level = 2
