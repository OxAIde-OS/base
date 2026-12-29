/* Public domain. */
/*
 * OpenBSD's i915_hdcp_interface.h, extended (Redox) with the names that
 * drm-kmod's intel_hdcp.c uses. The vendored file of this name follows the
 * GPL-2.0+ Linux header and is deleted by fetch-vendor.sh (OxAIde-OS/base#68).
 *
 * Nothing on Redox talks to the ME or GSC firmware: intel_hdcp_gsc*.c is not
 * built and no component binds these ops, so the enum values below are only
 * used inside the driver. Check them against the firmware interface before
 * using them for that.
 */

#ifndef _I915_HDCP_INTERFACE_H_
#define _I915_HDCP_INTERFACE_H_

#include <linux/types.h>
#include <drm/display/drm_hdcp.h>

struct device;

/* HDMI/DP ports by their enum port number; port A has its own value. */
enum hdcp_ddi {
	HDCP_DDI_INVALID_PORT = 0,
	HDCP_DDI_B = 1,
	HDCP_DDI_C,
	HDCP_DDI_D,
	HDCP_DDI_E,
	HDCP_DDI_F,
	HDCP_DDI_A = 7
};

/* intel_hdcp.c: cpu_transcoder | 0x10 for transcoders A-D. */
enum hdcp_transcoder {
	HDCP_INVALID_TRANSCODER = 0,
	HDCP_TRANSCODER_A = 0x10,
	HDCP_TRANSCODER_B,
	HDCP_TRANSCODER_C,
	HDCP_TRANSCODER_D
};

enum hdcp_port_type {
	HDCP_PORT_TYPE_INVALID,
	HDCP_PORT_TYPE_INTEGRATED
};

enum hdcp_wired_protocol {
	HDCP_PROTOCOL_INVALID,
	HDCP_PROTOCOL_HDMI,
	HDCP_PROTOCOL_DP
};

struct hdcp_port_data {
	enum hdcp_ddi hdcp_ddi;
	enum hdcp_transcoder hdcp_transcoder;
	uint8_t port_type;
	uint8_t protocol;
	struct hdcp2_streamid_type *streams;
	uint32_t seq_num_m;
	uint16_t k;
};

struct i915_hdcp_ops {
	int (*initiate_hdcp2_session)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_ake_init *);
	int (*verify_receiver_cert_prepare_km)(struct device *,
	    struct hdcp_port_data *, struct hdcp2_ake_send_cert *, bool *,
	    struct hdcp2_ake_no_stored_km *, size_t *);
	int (*verify_hprime)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_ake_send_hprime *);
	int (*store_pairing_info)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_ake_send_pairing_info *);
	int (*initiate_locality_check)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_lc_init *);
	int (*verify_lprime)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_lc_send_lprime *);
	int (*get_session_key)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_ske_send_eks *);
	int (*repeater_check_flow_prepare_ack)(struct device *,
	    struct hdcp_port_data *, struct hdcp2_rep_send_receiverid_list *,
	    struct hdcp2_rep_send_ack *);
	int (*verify_mprime)(struct device *, struct hdcp_port_data *,
	    struct hdcp2_rep_stream_ready *);
	int (*enable_hdcp_authentication)(struct device *,
	    struct hdcp_port_data *);
	int (*close_hdcp_session)(struct device *, struct hdcp_port_data *);
};

struct i915_hdcp_arbiter {
	void *hdcp_dev;
	const struct i915_hdcp_ops *ops;
};

#endif
