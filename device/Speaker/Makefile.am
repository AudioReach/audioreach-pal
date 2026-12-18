pkgconfigdir = $(libdir)/pkgconfig
pkgconfig_DATA = dev_speaker.pc
EXTRA_DIST = $(pkgconfig_DATA)

if BUILDSYSTEM_OPENWRT
AM_CPPFLAGS := -I $(top_srcdir)/device/Speaker/inc
AM_CPPFLAGS += -I $(top_srcdir)/inc
AM_CPPFLAGS += -I $(top_srcdir)/
AM_CPPFLAGS += -I $(top_srcdir)/utils/inc
AM_CPPFLAGS += -I $(top_srcdir)/device/inc
AM_CPPFLAGS += -I $(top_srcdir)/session/inc
AM_CPPFLAGS += -I $(top_srcdir)/stream/inc
AM_CPPFLAGS += -I $(top_srcdir)/session/SessionAR/inc
AM_CPPFLAGS += -I $(top_srcdir)/plugins/PluginManager/inc
AM_CPPFLAGS += -I $(top_srcdir)/resource_manager/inc
AM_CPPFLAGS += -I $(top_srcdir)/context_manager/inc
AM_CPPFLAGS += -I $(top_srcdir)/plugins/vui_interface/api/vui-interface

dev_speaker_sources = ./src/Speaker.cpp \
                      ./src/SpeakerProtection.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa883x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa884x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa885x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa885xI2s.cpp
else
AM_CPPFLAGS := -I $(top_srcdir)/device/Speaker/inc
AM_CPPFLAGS += -I $(top_srcdir)/inc
AM_CPPFLAGS += -I $(top_srcdir)
AM_CPPFLAGS += -I $(top_srcdir)/utils/inc
AM_CPPFLAGS += -I $(top_srcdir)/device/inc
AM_CPPFLAGS += -I $(top_srcdir)/session/inc
AM_CPPFLAGS += -I $(top_srcdir)/stream/inc
AM_CPPFLAGS += -I $(top_srcdir)/session/SessionAR/inc
AM_CPPFLAGS += -I $(top_srcdir)/plugins/PluginManager/inc
AM_CPPFLAGS += -I $(top_srcdir)/resource_manager/inc
AM_CPPFLAGS += -I $(top_srcdir)/context_manager/inc
AM_CPPFLAGS += -I $(top_srcdir)/plugins/vui_interface/api/vui-interface
AM_CPPFLAGS += -I $(top_srcdir)/plugins/codecs
AM_CPPFLAGS += @SPF_CFLAGS@
AM_CPPFLAGS += @AROUTE_CFLAGS@
AM_CPPFLAGS += @KVH2XML_CFLAGS@

dev_speaker_sources = $(top_srcdir)/device/Speaker/src/Speaker.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtection.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa883x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa884x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa885x.cpp \
                      $(top_srcdir)/device/Speaker/src/SpeakerProtectionwsa885xI2s.cpp
endif


library_includedir = $(includedir)/dev_speaker

pluginlibdir = @PAL_PLUGIN_DIR@
pluginlib_LTLIBRARIES = libdev_speaker.la
libdev_speaker_la_SOURCES   = $(dev_speaker_sources)
libdev_speaker_la_LIBADD    = @GLIB_LIBS@ -lexpat -ltinyalsa -ltinycompress -laudioroute
libdev_speaker_la_LIBADD    += -L${abs_top_builddir}/session/SessionAR/.libs -lsession_ar
libdev_speaker_la_LIBADD   += -L${abs_top_builddir}/.libs -laudioreach-pal
libdev_speaker_la_CPPFLAGS := $(AM_CPPFLAGS)
libdev_speaker_la_CPPFLAGS += -std=c++14
libdev_speaker_la_LDFLAGS   = -shared -avoid-version -Wl,-rpath,'$$ORIGIN'
libdev_speaker_la_CPPFLAGS += @GLIB_CFLAGS@   -include glib.h

libdev_speaker_la_CPPFLAGS += -DACD_SM_FILEPATH=\"/etc/models/acd/\"
libdev_speaker_la_CPPFLAGS += -D__unused=__attribute__\(\(__unused__\)\) -DLINUX_ENABLED

if BUILDSYSTEM_OPENWRT
libdev_speaker_la_LIBADD += -lglib-2.0 -llog
else
libdev_speaker_la_CPPFLAGS += -DPAL_USE_SYSLOG -DLINUX_ENABLED  -DATRACE_UNSUPPORTED -DCARD_STATE_UNSUPPORTED -DPAL_SIGNAL_HANDLER_UNSUPPORTED -DA2DP_SINK_SUPPORTED -DVUI_DMGR_AUDIO_UNSUPPORTED -DAUDIO_FEATURE_STATS_UNSUPPORTED
endif

if CUTILS_SUPPORTED
libdev_speaker_la_CPPFLAGS += -DPAL_CUTILS_SUPPORTED
libdev_speaker_la_LIBADD += -lcutils
endif

if ENABLE_SPKR_PROT_RX_FIRST
libdev_speaker_la_CPPFLAGS += -DENABLE_SPKR_PROT_RX_FIRST
endif

if USE_G_STR_FUNC
libdev_speaker_la_CPPFLAGS +=-Dstrlcpy=g_strlcpy -Dstrlcat=g_strlcat
endif
