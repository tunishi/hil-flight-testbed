# PlatformIO'nun stm32cube framework'ü ST'nin USB Device kütüphanesini
# kendiliğinden derlemez. Bu betik paketin içindeki Core + CDC kaynaklarını
# derlemeye ekler; kütüphaneyi repoya kopyalamıyoruz.
Import("env")
import os

fw = env.PioPlatform().get_package_dir("framework-stm32cubef4")
mw = os.path.join(fw, "Middlewares", "ST", "STM32_USB_Device_Library")

env.Append(CPPPATH=[
    os.path.join(mw, "Core", "Inc"),
    os.path.join(mw, "Class", "CDC", "Inc"),
])

env.BuildSources(
    os.path.join("$BUILD_DIR", "usb_core"),
    os.path.join(mw, "Core", "Src"),
    src_filter=["+<*>", "-<*_template.c>"],
)
env.BuildSources(
    os.path.join("$BUILD_DIR", "usb_cdc"),
    os.path.join(mw, "Class", "CDC", "Src"),
    src_filter=["+<usbd_cdc.c>"],
)
