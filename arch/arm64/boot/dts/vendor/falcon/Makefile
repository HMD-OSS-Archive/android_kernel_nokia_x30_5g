TARGET_DTS_CONFIG := $(subst $\",,$(CONFIG_TARGET_PRODUCT_NAME))
$(warning "$(CONFIG_TARGET_PRODUCT_NAME) is set")

dtbo-$(CONFIG_ARCH_HOLI) += $(TARGET_DTS_CONFIG)-qrd-nopmi-overlay.dtbo
$(TARGET_DTS_CONFIG)-qrd-nopmi-overlay.dtbo-base := blair.dtb

always		:= $(dtb-y)
subdir-y	:= $(dts-dirs)
clean-files	:= *.dtb *.dtbo
