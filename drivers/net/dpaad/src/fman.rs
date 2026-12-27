//! FMan v3H global init, MURAM allocation, RX/TX port setup, mEMAC, and MDIO PHY polling.

#![allow(dead_code)]

use std::ptr::write_volatile;

use crate::ccsr::{dsb_sy, rd_be32, wr_be32};
use crate::regs::*;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkState {
    pub up: bool,
    pub speed: u32,
    pub full: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct FmanPortIds {
    pub mac_off: usize,
    pub rx_port_off: usize,
    pub rx_port_id: u8,
    pub tx_port_off: usize,
    pub tx_port_id: u8,
    pub tx_qman_channel: u16,
    pub phy_mdio_off: usize,
    pub phy_addr: u8,
    pub pcs_mdio_off: usize,
    pub pcs_addr: u8,
}

/// Port layout for FRWY-LS1046A "DPAA port 1" (`fm1-mac5`, `/soc/fman@1a00000/ethernet@e8000`).
pub const FM1_MAC5_DEFAULT: FmanPortIds = FmanPortIds {
    mac_off: 0xe8000,
    rx_port_off: 0x8c000,
    rx_port_id: 0x0c,
    tx_port_off: 0xac000,
    tx_port_id: 0x2c,
    tx_qman_channel: 0x806,
    phy_mdio_off: 0xfd000,
    phy_addr: 0x1d,
    pcs_mdio_off: 0xeb000,
    pcs_addr: 0x01,
};

pub struct FmanController {
    base: usize,
    ids: FmanPortIds,
    total_fifo_size: u32,
    accumulated_fifo_size: u32,
    total_num_of_tasks: u8,
    accumulated_tasks: u8,
    accumulated_open_dmas: u8,
    max_commq_plus1: u8,
    qmi_max_tnums: u32,
    accumulated_deq_tnums: u32,
    max_port_fifo_size: u32,
    major: u8,
    minor: u8,
    last_link: Option<LinkState>,
}

impl FmanController {
    pub unsafe fn init(
        fman_base: usize,
        ids: FmanPortIds,
        mac: [u8; 6],
        rx_bpid: u8,
        rx_buf_size: u16,
        rx_fqid: u32,
        rx_err_fqid: u32,
        tx_err_fqid: u32,
    ) -> Result<Self, String> {
        let rev1 = rd_be32(fman_base + FM_FPM_OFF, FM_FPM_IP_REV_1);
        let major = ((rev1 >> 8) & 0xff) as u8;
        let minor = (rev1 & 0xff) as u8;
        log::info!("dpaad: FMan rev {major}.{minor} (IP_REV_1={rev1:#010x})");

        if major != 6 {
            return Err(format!("unexpected FMan major version {major} (expected 6)"));
        }

        // FMan v3L (minor 1/4) vs FMan v3H (minor 0/2/3)
        let (bmi_max_fifo_size, fm_iram_size, total_fifo_size, total_num_of_tasks) =
            if minor == 1 || minor == 4 {
                (
                    192 * 1024u32,
                    if minor == 1 { 32 * 1024usize } else { 64 * 1024usize },
                    156 * 1024u32,
                    59u8,
                )
            } else {
                (384 * 1024u32, 64 * 1024usize, 295 * 1024u32, 124u8)
            };

        let max_port_fifo_size = bmi_max_fifo_size.min(1024 * 256);

        let mut fm = Self {
            base: fman_base,
            ids,
            total_fifo_size,
            accumulated_fifo_size: 0,
            total_num_of_tasks,
            accumulated_tasks: 0,
            accumulated_open_dmas: 0,
            max_commq_plus1: 84,
            qmi_max_tnums: 64,
            accumulated_deq_tnums: 0,
            max_port_fifo_size,
            major,
            minor,
            last_link: None,
        };

        fm.global_init(fm_iram_size)?;
        fm.init_tx_port(tx_err_fqid)?;
        fm.init_rx_port(rx_bpid, rx_buf_size, rx_fqid, rx_err_fqid)?;
        fm.init_memac(mac)?;

        // Check internal Lynx PCS status & log it
        let pcs_bmsr = fm.mdio_read(ids.pcs_mdio_off, ids.pcs_addr, 1);
        let pcs_ifm = fm.mdio_read(ids.pcs_mdio_off, ids.pcs_addr, 0x14);
        log::info!(
            "dpaad: PCS mdio@{:#x} addr {} BMSR={:?} IF_MODE={:?}",
            ids.pcs_mdio_off,
            ids.pcs_addr,
            pcs_bmsr.map(|v| format!("{v:#06x}")),
            pcs_ifm.map(|v| format!("{v:#06x}")),
        );
        if let Ok(ifm) = pcs_ifm {
            if (ifm & 0x0001) == 0 {
                // Enable SGMII/QSGMII IF_MODE & AN on Lynx PCS if unconfigured
                let _ = fm.mdio_write(ids.pcs_mdio_off, ids.pcs_addr, 0x14, 0x0009);
                let _ = fm.mdio_write(ids.pcs_mdio_off, ids.pcs_addr, 0x04, 0x0001);
                let _ = fm.mdio_write(ids.pcs_mdio_off, ids.pcs_addr, 0x12, 0x06a0);
                let _ = fm.mdio_write(ids.pcs_mdio_off, ids.pcs_addr, 0x13, 0x0003);
                let _ = fm.mdio_write(ids.pcs_mdio_off, ids.pcs_addr, 0x00, 0x1140);
            }
        }

        fm.update_link();
        fm.enable_ports();
        Ok(fm)
    }

    unsafe fn global_init(&mut self, fm_iram_size: usize) -> Result<(), String> {
        let fpm = self.base + FM_FPM_OFF;
        let dma = self.base + FM_DMA_OFF;
        let bmi = self.base + FM_BMI_OFF;
        let qmi = self.base + FM_QMI_OFF;
        let hwp = self.base + FM_HWP_OFF;
        let imem = self.base + FM_IMEM_OFF;

        // Clear Congestion Group Plan table
        for i in 0..256 {
            write_volatile((self.base + FM_CGP_OFF + i) as *mut u8, 0);
        }

        // Save per-port LIODN offsets across reset
        let mut spliodn = [0u32; 63];
        for i in 0..63 {
            spliodn[i] = rd_be32(bmi, 0x304 + i * 4);
        }

        // Perform FMan soft reset
        wr_be32(fpm, FM_FPM_RSTC, FM_FPM_RSTC_FM_RESET);
        dsb_sy();
        let mut reset_ok = false;
        for _ in 0..1000 {
            if (rd_be32(fpm, FM_FPM_RSTC) & FM_FPM_RSTC_FM_RESET) == 0 {
                reset_ok = true;
                break;
            }
            std::thread::sleep(std::time::Duration::from_micros(10));
        }
        if !reset_ok {
            return Err("FMan reset timeout".into());
        }

        // Resume QMI if halt-not-busy
        if (rd_be32(qmi, FM_QMI_GS) & 0x2000_0000) != 0 {
            let ee = rd_be32(fpm, FM_FPM_EE) & !(0x8000_0000 | 0x4000_0000 | 0x2000_0000);
            wr_be32(fpm, FM_FPM_EE, ee | 0x0001_0000);
            for _ in 0..1000 {
                if (rd_be32(qmi, FM_QMI_GS) & 0x2000_0000) == 0 {
                    break;
                }
            }
        }

        // Clear IRAM (write 0xffffffff to prevent ECC traps)
        wr_be32(imem, FM_IRAM_IADD, FM_IRAM_IADD_AIE);
        for _ in 0..1000 {
            if rd_be32(imem, FM_IRAM_IADD) == FM_IRAM_IADD_AIE {
                break;
            }
        }
        for _ in 0..(fm_iram_size / 4) {
            wr_be32(imem, FM_IRAM_IDATA, 0xffff_ffff);
        }
        wr_be32(imem, FM_IRAM_IADD, (fm_iram_size as u32) - 4);
        for _ in 0..1000 {
            if rd_be32(imem, FM_IRAM_IDATA) == 0xffff_ffff {
                break;
            }
        }

        // Clear MURAM (384 KiB)
        let muram_words = FM_MURAM_SIZE / 4;
        for w in 0..muram_words {
            write_volatile((self.base as *mut u32).add(w), 0);
        }

        // Allocate MURAM: DMA CAM at offset 0 (64 * 64 = 4096 B), BMI FIFO at 0x1000
        let cam_offset = 0u32;
        let fifo_offset = 0x1000u32;

        // DMA init (FMan v3: AID_MODE = OUT_PORT_ID = 0, thresholds default)
        let dmsr = rd_be32(dma, FM_DMA_SR);
        wr_be32(dma, FM_DMA_SR, dmsr | 0x0f00_0000);
        // CEN = (64/8 - 1) << 13 = 7 << 13 = 0xe000, SECURE_PROT = 0x800, BER/ECC off
        wr_be32(dma, FM_DMA_MR, (7 << 13) | 0x0000_0800);
        wr_be32(dma, FM_DMA_TR, (0x3fu32 << 24) | (96 << 16) | 96);
        wr_be32(dma, FM_DMA_HY, (0x2au32 << 24) | (64 << 16) | 64);
        wr_be32(dma, FM_DMA_SETR, 0);
        wr_be32(dma, FM_DMA_WCR, 0);
        wr_be32(dma, FM_DMA_EBCR, cam_offset);

        // FPM init
        wr_be32(fpm, FM_FPM_MXD, 0);
        wr_be32(fpm, FM_FPM_DIST1, (16 << 24) | (16 << 16) | (16 << 8) | 16);
        wr_be32(fpm, FM_FPM_DIST2, (16 << 24) | (16 << 16) | (16 << 8) | 16);
        wr_be32(fpm, FM_FPM_EE, 0xe000_000c);
        for i in 0..4 {
            wr_be32(fpm, FM_FPM_CEV_0 + i * 4, 0xffff_ffff);
        }
        wr_be32(fpm, FM_FPM_RCR, 0x0000_c000);
        wr_be32(fpm, FM_FPM_RIE, 0);

        // BMI init
        let cfg1 = (fifo_offset / 0x100) | (((self.total_fifo_size / 0x100) - 1) << 16);
        wr_be32(bmi, FM_BMI_CFG1, cfg1);
        let cfg2 = ((self.total_num_of_tasks as u32 - 1) & 0x3f) << 16;
        wr_be32(bmi, FM_BMI_CFG2, cfg2);
        wr_be32(bmi, FM_BMI_IEVR, 0xf000_0000);
        wr_be32(bmi, FM_BMI_IER, 0);

        // Restore LIODN offsets (important even with SMMU bypassed)
        for i in 0..63 {
            wr_be32(bmi, 0x304 + i * 4, spliodn[i]);
        }

        // QMI init
        wr_be32(qmi, FM_QMI_EIE, 0xffff_ffff);
        wr_be32(qmi, FM_QMI_EIEN, 0);
        wr_be32(qmi, FM_QMI_IE, 0xffff_ffff);
        wr_be32(qmi, FM_QMI_IEN, 0);

        // HWP enable
        wr_be32(hwp, FM_HWP_RPIMAC, HWP_RPIMAC_PEN);

        // Enable BMI & QMI
        let qmi_def_tnums = 32u32;
        wr_be32(bmi, FM_BMI_INIT, 0x8000_0000);
        wr_be32(
            qmi,
            FM_QMI_GC,
            0x0800_0000 | (qmi_def_tnums << 8) | qmi_def_tnums | 0x8000_0000 | 0x4000_0000,
        );
        wr_be32(fpm, FM_FPM_TSC2, 1 << 16);
        wr_be32(fpm, FM_FPM_TSC1, FM_FPM_TS_CTL_EN);
        dsb_sy();
        Ok(())
    }

    unsafe fn alloc_port_resources(
        &mut self,
        port_id: u8,
        fifo_bufs: u32,
        tasks: u8,
        open_dmas: u8,
        deq_pipeline_depth: u32,
        is_tx: bool,
    ) -> Result<(), String> {
        let bmi = self.base + FM_BMI_OFF;
        let qmi = self.base + FM_QMI_OFF;
        let fpm = self.base + FM_FPM_OFF;

        if self.accumulated_tasks + tasks > self.total_num_of_tasks {
            return Err("FMan tasks exhausted".into());
        }
        self.accumulated_tasks += tasks;
        let pp_off = (port_id as usize - 1) * 4;
        let mut pp = rd_be32(bmi, FM_BMI_PP_BASE + pp_off) & !0x3f0f_0000;
        pp |= (tasks as u32 - 1) << 24;
        wr_be32(bmi, FM_BMI_PP_BASE + pp_off, pp);

        if is_tx {
            self.accumulated_deq_tnums += deq_pipeline_depth;
            let mut gc = rd_be32(qmi, FM_QMI_GC);
            let enq_th = (gc & 0x3f00) >> 8;
            if enq_th >= (self.qmi_max_tnums - self.accumulated_deq_tnums) {
                let new_enq = self.qmi_max_tnums - self.accumulated_deq_tnums - 1;
                gc = (gc & !0x3f00) | (new_enq << 8);
            }
            let deq_th = gc & 0x3f;
            if deq_th <= self.accumulated_deq_tnums && deq_th < self.qmi_max_tnums - 1 {
                let new_deq = self.accumulated_deq_tnums + 1;
                gc = (gc & !0x3f) | new_deq;
            }
            wr_be32(qmi, FM_QMI_GC, gc);
        }

        let fifo_bytes = fifo_bufs * 0x100;
        if self.accumulated_fifo_size + fifo_bytes > self.total_fifo_size {
            return Err("FMan FIFO exhausted".into());
        }
        self.accumulated_fifo_size += fifo_bytes;
        wr_be32(bmi, FM_BMI_PFS_BASE + pp_off, fifo_bufs - 1);

        if self.accumulated_open_dmas + open_dmas > self.max_commq_plus1 {
            return Err("FMan open DMAs exhausted".into());
        }
        self.accumulated_open_dmas += open_dmas;
        let mut pp = rd_be32(bmi, FM_BMI_PP_BASE + pp_off) & !0x0000_0f0f;
        pp |= (open_dmas as u32 - 1) << 8;
        wr_be32(bmi, FM_BMI_PP_BASE + pp_off, pp);

        // Set FPM Port_ID FmCtl association
        let mut prc = (port_id as u32) << 24 | 0x0000_0003;
        if (port_id % 2) != 0 {
            prc |= 1 << 16;
        } else {
            prc |= 2 << 16;
        }
        wr_be32(fpm, FM_FPM_PRC, prc);
        Ok(())
    }

    unsafe fn init_tx_port(&mut self, err_fqid: u32) -> Result<(), String> {
        let pbase = self.base + self.ids.tx_port_off;
        let port_id = self.ids.tx_port_id;
        let qman_ch = self.ids.tx_qman_channel;

        self.alloc_port_resources(port_id, 50, 4, 3, 2, true)?;

        // BMI TX regs
        wr_be32(pbase, TX_BMI_TCFG, 0);
        wr_be32(pbase, TX_BMI_TDA, 0); // no DMA swap
        // Errata A005127 for v3 TX 1G port: 0x00001013
        wr_be32(pbase, TX_BMI_TFP, 0x0000_1013);
        wr_be32(pbase, TX_BMI_TFED, 0);
        // No internal context copied back on TX
        wr_be32(pbase, TX_BMI_TICP, 0);
        // Frame attributes: order restoration
        wr_be32(pbase, TX_BMI_TFCA, 0x8000_0000);
        wr_be32(pbase, TX_BMI_TFDNE, NIA_ENG_QMI_DEQ);
        wr_be32(pbase, TX_BMI_TFENE, NIA_ENG_QMI_ENQ | NIA_ORDER_RESTOR);
        // fmbm_tcfqid == 0 + BMI_EBD_EN causes FMan TX to release buffer to fd.bpid automatically
        wr_be32(pbase, TX_BMI_TFNE, BMI_EBD_EN | NIA_BMI_AC_FETCH_ALL_FRAME);
        wr_be32(pbase, TX_BMI_TCFQID, 0);
        wr_be32(pbase, TX_BMI_TEFQID, err_fqid & 0x00ff_ffff);

        // QMI TX regs
        let pqmi = pbase + PORT_QMI_OFF;
        wr_be32(pqmi, PORT_QMI_PNEN, NIA_ENG_BMI | NIA_BMI_AC_TX_RELEASE);
        wr_be32(pqmi, PORT_QMI_PNDN, NIA_ENG_BMI | NIA_BMI_AC_TX);
        let deq_sp = (qman_ch as u32) & 0xf;
        let pndc = 0x8000_0000 // high prio
            | 0x1000_0000      // TYPE1 (BY_PRI)
            | 0x0300_0000      // PREFETCH_FULL
            | (deq_sp << 20)
            | 0x1400;          // TX byte_cnt
        wr_be32(pqmi, PORT_QMI_PNDC, pndc);
        dsb_sy();
        Ok(())
    }

    unsafe fn init_rx_port(
        &mut self,
        bpid: u8,
        buf_size: u16,
        dflt_fqid: u32,
        err_fqid: u32,
    ) -> Result<(), String> {
        let pbase = self.base + self.ids.rx_port_off;
        let port_id = self.ids.rx_port_id;

        self.alloc_port_resources(port_id, 50, 4, 2, 1, false)?;

        // Clear unused BPools and program pool 0
        let pool_val = 0x8000_0000 // VALID
            | 0x4000_0000 // EN_COUNTER
            | (((bpid as u32) & 0x3f) << 16)
            | (buf_size as u32);
        wr_be32(pbase, RX_BMI_EBMPI_0, pool_val);
        for i in 1..8 {
            wr_be32(pbase, RX_BMI_EBMPI_0 + i * 4, 0);
        }
        wr_be32(pbase, RX_BMI_MPD, 0);

        // DMA attributes: WRITE_OPTIMIZE
        wr_be32(pbase, RX_BMI_RDA, 0x0010_0000);
        // RX FIFO parameters
        let thr_units = (self.max_port_fifo_size / 0x100) - 1;
        wr_be32(pbase, RX_BMI_RFP, (thr_units << 16) | thr_units);
        // Cut 4-byte FCS at end unless errata A006320 applies (FMan v3 minor 0/3: MAC strips CRC).
        let cut_end = if self.major == 6 && (self.minor == 0 || self.minor == 3) {
            0
        } else {
            4 << 16
        };
        wr_be32(pbase, RX_BMI_RFED, cut_end);
        // Internal context = 0, data starts cleanly at ext buffer start margin 64
        wr_be32(pbase, RX_BMI_RICP, 0);
        wr_be32(pbase, RX_BMI_RIM, 0);
        wr_be32(pbase, RX_BMI_REBM, 64 << 16);
        // Frame attributes: order + sync + RX_MR_DEF
        wr_be32(pbase, RX_BMI_RFCA, 0x823c_0000);
        // Next engines: BMI -> HWP -> BMI enqueue -> QMI enqueue (bypass KeyGen for single queue)
        wr_be32(pbase, RX_BMI_RFNE, NIA_ENG_HWP);
        wr_be32(pbase, RX_BMI_RFPNE, NIA_ENG_BMI | NIA_BMI_AC_ENQ_FRAME);
        wr_be32(pbase, RX_BMI_RFENE, NIA_ENG_QMI_ENQ | NIA_ORDER_RESTOR);
        wr_be32(pbase, RX_BMI_RFQID, dflt_fqid & 0x00ff_ffff);
        wr_be32(pbase, RX_BMI_REFQID, err_fqid & 0x00ff_ffff);
        // Discard classification discard; enqueue other errors or leave 0 to inspect
        wr_be32(pbase, RX_BMI_RFSDM, 0x0002_0000);
        wr_be32(pbase, RX_BMI_RFSEM, 0x000d_c0e0);

        // Port HWP setup
        let hwp = pbase + PORT_HWP_OFF;
        wr_be32(hwp, PORT_HWP_PCAC, HWP_PCAC_PSTOP);
        for _ in 0..1000 {
            if (rd_be32(hwp, PORT_HWP_PCAC) & HWP_PCAC_PSTAT) == 0 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_micros(1));
        }
        for i in 0..16 {
            wr_be32(hwp, i * 8, 0);
            wr_be32(hwp, i * 8 + 4, 0xffff_ffff);
        }
        // Short packet padding removal on TCP (0xa) and UDP (0xb)
        wr_be32(hwp, 0xa * 8, 0x8000_0000);
        wr_be32(hwp, 0xb * 8, 0x8000_0000);
        wr_be32(hwp, PORT_HWP_PCAC, 0);
        for _ in 0..1000 {
            if (rd_be32(hwp, PORT_HWP_PCAC) & HWP_PCAC_PSTAT) != 0 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_micros(1));
        }

        // Port QMI RX
        wr_be32(pbase + PORT_QMI_OFF, PORT_QMI_PNEN, NIA_ENG_BMI | NIA_BMI_AC_RELEASE);
        dsb_sy();
        Ok(())
    }

    unsafe fn init_memac(&self, mac: [u8; 6]) -> Result<(), String> {
        let mbase = self.base + self.ids.mac_off;
        // Soft reset mEMAC
        let mut cmd = rd_be32(mbase, MEMAC_COMMAND_CONFIG);
        cmd |= MEMAC_CMD_SW_RESET;
        wr_be32(mbase, MEMAC_COMMAND_CONFIG, cmd);
        for _ in 0..1000 {
            if (rd_be32(mbase, MEMAC_COMMAND_CONFIG) & MEMAC_CMD_SW_RESET) == 0 {
                break;
            }
            std::thread::sleep(std::time::Duration::from_micros(1));
        }

        // Program primary MAC address
        let addr0 = (mac[0] as u32)
            | ((mac[1] as u32) << 8)
            | ((mac[2] as u32) << 16)
            | ((mac[3] as u32) << 24);
        let addr1 = (mac[4] as u32) | ((mac[5] as u32) << 8);
        wr_be32(mbase, MEMAC_MAC_ADDR_0, addr0);
        wr_be32(mbase, MEMAC_MAC_ADDR_1, addr1);

        let mut cfg = MEMAC_CMD_NO_LEN_CHK | MEMAC_CMD_TX_PAD_EN | MEMAC_CMD_PAUSE_IGNORE;
        if !(self.major == 6 && (self.minor == 0 || self.minor == 3)) {
            cfg |= MEMAC_CMD_CRC_FWD;
        }
        wr_be32(mbase, MEMAC_COMMAND_CONFIG, cfg);
        wr_be32(mbase, MEMAC_MAXFRM, 1536);
        wr_be32(mbase, MEMAC_PAUSE_QUANTA_0, 0xf000);
        wr_be32(mbase, MEMAC_PAUSE_THRESH_0, 0);
        wr_be32(mbase, MEMAC_IEVENT, 0xffff_ffff);
        wr_be32(mbase, MEMAC_IMASK, 0);
        wr_be32(mbase, MEMAC_TX_FIFO_SECTIONS, 0x0010_0020);
        wr_be32(mbase, MEMAC_IF_MODE, MEMAC_IF_MODE_GMII | MEMAC_IF_MODE_1000);
        dsb_sy();
        Ok(())
    }

    unsafe fn enable_ports(&self) {
        let tx = self.base + self.ids.tx_port_off;
        let rx = self.base + self.ids.rx_port_off;
        let qmi_tx = rd_be32(tx + PORT_QMI_OFF, PORT_QMI_PNC) | QMI_PORT_CFG_EN;
        wr_be32(tx + PORT_QMI_OFF, PORT_QMI_PNC, qmi_tx);
        let bmi_tx = rd_be32(tx, TX_BMI_TCFG) | BMI_PORT_CFG_EN;
        wr_be32(tx, TX_BMI_TCFG, bmi_tx);
        let bmi_rx = rd_be32(rx, RX_BMI_RCFG) | BMI_PORT_CFG_EN;
        wr_be32(rx, RX_BMI_RCFG, bmi_rx);
        dsb_sy();
    }

    pub unsafe fn mdio_read(&self, mdio_off: usize, phy: u8, reg: u8) -> Result<u16, &'static str> {
        let m = self.base + mdio_off;
        let cfg = rd_be32(m, MDIO_CFG) & (MDIO_CFG_CLK_DIV_MASK | MDIO_CFG_HOLD_MASK);
        wr_be32(m, MDIO_CFG, cfg);
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_CFG) & MDIO_CFG_BSY) == 0 {
                break;
            }
        }
        let ctrl = ((phy as u32) << MDIO_CTL_PHY_ADDR_SHIFT) | (reg as u32) | MDIO_CTL_READ;
        wr_be32(m, MDIO_CTRL, ctrl);
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_CFG) & MDIO_CFG_BSY) == 0 {
                break;
            }
        }
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_DATA) & MDIO_DATA_BSY) == 0 {
                let data = rd_be32(m, MDIO_DATA) as u16;
                if (rd_be32(m, MDIO_CFG) & MDIO_CFG_READ_ERR) != 0 {
                    return Err("MDIO read error");
                }
                return Ok(data);
            }
        }
        Err("MDIO read timeout")
    }

    pub unsafe fn mdio_write(
        &self,
        mdio_off: usize,
        phy: u8,
        reg: u8,
        val: u16,
    ) -> Result<(), &'static str> {
        let m = self.base + mdio_off;
        let cfg = rd_be32(m, MDIO_CFG) & (MDIO_CFG_CLK_DIV_MASK | MDIO_CFG_HOLD_MASK);
        wr_be32(m, MDIO_CFG, cfg);
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_CFG) & MDIO_CFG_BSY) == 0 {
                break;
            }
        }
        let ctrl = ((phy as u32) << MDIO_CTL_PHY_ADDR_SHIFT) | (reg as u32);
        wr_be32(m, MDIO_CTRL, ctrl);
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_CFG) & MDIO_CFG_BSY) == 0 {
                break;
            }
        }
        wr_be32(m, MDIO_DATA, val as u32);
        for _ in 0..10_000 {
            if (rd_be32(m, MDIO_DATA) & MDIO_DATA_BSY) == 0 {
                return Ok(());
            }
        }
        Err("MDIO write timeout")
    }

    pub unsafe fn update_link(&mut self) -> bool {
        let mdio = self.ids.phy_mdio_off;
        let phy = self.ids.phy_addr;
        // Read BMSR twice (link status bit 2 is latched low)
        let _ = self.mdio_read(mdio, phy, 1);
        let bmsr = match self.mdio_read(mdio, phy, 1) {
            Ok(v) => v,
            Err(_) => return false,
        };
        let up = (bmsr & 0x0004) != 0;

        let mut speed = 0u32;
        let mut full = false;
        if up {
            let ctrl1000 = self.mdio_read(mdio, phy, 9).unwrap_or(0);
            let stat1000 = self.mdio_read(mdio, phy, 10).unwrap_or(0);
            let adv = self.mdio_read(mdio, phy, 4).unwrap_or(0);
            let lpa = self.mdio_read(mdio, phy, 5).unwrap_or(0);

            if (ctrl1000 & 0x0200) != 0 && (stat1000 & 0x0800) != 0 {
                speed = 1000;
                full = true;
            } else if (ctrl1000 & 0x0100) != 0 && (stat1000 & 0x0400) != 0 {
                speed = 1000;
                full = false;
            } else {
                let common = adv & lpa;
                if (common & 0x0100) != 0 {
                    speed = 100;
                    full = true;
                } else if (common & 0x0080) != 0 {
                    speed = 100;
                    full = false;
                } else if (common & 0x0040) != 0 {
                    speed = 10;
                    full = true;
                } else {
                    speed = 10;
                    full = false;
                }
            }
        }

        let new_state = LinkState { up, speed, full };
        let changed = self.last_link != Some(new_state);
        if changed {
            self.last_link = Some(new_state);
            let mbase = self.base + self.ids.mac_off;
            let mut cmd = rd_be32(mbase, MEMAC_COMMAND_CONFIG);
            if up {
                let mut if_mode = MEMAC_IF_MODE_GMII;
                if !full {
                    if_mode |= MEMAC_IF_MODE_HD;
                }
                if_mode |= match speed {
                    1000 => MEMAC_IF_MODE_1000,
                    100 => MEMAC_IF_MODE_100,
                    _ => MEMAC_IF_MODE_10,
                };
                wr_be32(mbase, MEMAC_IF_MODE, if_mode);
                wr_be32(mbase, MEMAC_TX_FIFO_SECTIONS, 0x0010_0020);
                cmd |= MEMAC_CMD_RX_EN | MEMAC_CMD_TX_EN;
                wr_be32(mbase, MEMAC_COMMAND_CONFIG, cmd);
                log::info!(
                    "dpaad: link UP {speed} Mb/s {} (BMSR={bmsr:#06x})",
                    if full { "full" } else { "half" }
                );
            } else {
                cmd &= !(MEMAC_CMD_RX_EN | MEMAC_CMD_TX_EN);
                wr_be32(mbase, MEMAC_COMMAND_CONFIG, cmd);
                log::info!("dpaad: link DOWN (BMSR={bmsr:#06x})");
            }
        }
        changed
    }

    pub fn link(&self) -> Option<LinkState> {
        self.last_link
    }

    pub fn is_up(&self) -> bool {
        self.last_link.is_some_and(|l| l.up)
    }

    pub unsafe fn port_stats(&self) -> (u32, u32) {
        let rx_frames = rd_be32(self.base + self.ids.rx_port_off, RX_BMI_RFRC);
        let tx_frames = rd_be32(self.base + self.ids.tx_port_off, TX_BMI_TFRC);
        (rx_frames, tx_frames)
    }

    /// Diagnostic only (stall dump): RX port and global FMan status registers.
    pub unsafe fn dump(&self) -> String {
        let rx = self.base + self.ids.rx_port_off;
        format!(
            "fman: rx_rcfg={:#x} rx_rst={:#x} bmi_ievr={:#x} qmi_gs={:#x} qmi_eie={:#x} fpm_ee={:#x}",
            rd_be32(rx, RX_BMI_RCFG),
            rd_be32(rx, RX_BMI_RST),
            rd_be32(self.base + FM_BMI_OFF, FM_BMI_IEVR),
            rd_be32(self.base + FM_QMI_OFF, FM_QMI_GS),
            rd_be32(self.base + FM_QMI_OFF, FM_QMI_EIE),
            rd_be32(self.base + FM_FPM_OFF, FM_FPM_EE),
        )
    }

    pub fn rev(&self) -> (u8, u8) {
        (self.major, self.minor)
    }
}
