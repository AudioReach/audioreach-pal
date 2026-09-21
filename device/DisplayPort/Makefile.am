pkgconfigdir = $(libdir)/pkgconfig
pkgconfig_DATA = dev_display.pc
EXTRA_DIST = $(pkgconfig_DATA)

if ENABLE_UPSTREAM_SUPPORT
displayport_src = $(top_srcdir)/device/DisplayPort/src/DisplayPortUpstream.cpp
else
displayport_src = $(top_srcdir)/device/DisplayPort/src/DisplayPort.cpp
endif

if BUILDSYSTEM_OPENWRT
AM_CPPFLAGS := -I $(top_srcdir)/device/DisplayPort/inc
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

dev_display_sources = $(displayport_src)
else
AM_CPPFLAGS := -I $(top_srcdir)/device/DisplayPort/inc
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

dev_display_sources = $(displayport_src)
endif

if ENABLE_UPSTREAM_SUPPORT
AM_CPPFLAGS += -DENABLE_UPSTREAM_SUPPORT
endif

library_includedir = $(includedir)/dev_display

pluginlibdir = @PAL_PLUGIN_DIR@
pluginlib_LTLIBRARIES = libdev_display.la
libdev_display_la_SOURCES   = $(dev_display_sources)
libdev_display_la_LIBADD    = @GLIB_LIBS@ -lexpat -ltinyalsa -ltinycompress
libdev_display_la_LIBADD    += -L${abs_top_builddir}/session/SessionAR/.libs -lsession_ar
libdev_display_la_LIBADD   += -L${abs_top_builddir}/.libs -laudioreach-pal
libdev_display_la_CPPFLAGS := $(AM_CPPFLAGS)
libdev_display_la_CPPFLAGS += -std=c++14
libdev_display_la_LDFLAGS   = -shared -avoid-version -Wl,-rpath,'$$ORIGIN'

libdev_display_la_CPPFLAGS += @GLIB_CFLAGS@ -include glib.h

libdev_display_la_CPPFLAGS += -DACD_SM_FILEPATH=\"/etc/models/acd/\"
libdev_display_la_CPPFLAGS += -D__unused=__attribute__\(\(__unused__\)\) -DLINUX_ENABLED
libdev_display_la_list      = $(top_srcdir)/configs/$(MACHINE_ENABLED)/kvh2xml.xml \
                                 $(top_srcdir)/configs/$(MACHINE_ENABLED)/usecaseKvManager.xml


if BUILDSYSTEM_OPENWRT
libdev_display_la_LIBADD += -lglib-2.0 -llog
else
libdev_display_la_CPPFLAGS += -DPAL_USE_SYSLOG -DLINUX_ENABLED -DATRACE_UNSUPPORTED -DCARD_STATE_UNSUPPORTED -DPAL_SIGNAL_HANDLER_UNSUPPORTED -DA2DP_SINK_SUPPORTED -DVUI_DMGR_AUDIO_UNSUPPORTED -DAUDIO_FEATURE_STATS_UNSUPPORTED
endif

if CUTILS_SUPPORTED
libdev_display_la_CPPFLAGS += -DPAL_CUTILS_SUPPORTED
libdev_display_la_LIBADD += -lcutils
endif

if USE_G_STR_FUNC
libdev_display_la_CPPFLAGS +=-Dstrlcpy=g_strlcpy -Dstrlcat=g_strlcat
endif
