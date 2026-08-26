vendor := $(srctree)/$(src)

ifneq "$(wildcard $(vendor)/qcom)" ""
ifeq (,$(filter falcon sentry, $(TARGET_PRODUCT)))
	subdir-y += qcom
endif	
endif

####  $(TARGET_DTS_CONFIG)  is project name, here is punisher
ifneq "$(wildcard $(vendor)/$(TARGET_DTS_CONFIG))" ""
	subdir-y += $(TARGET_DTS_CONFIG)
endif
