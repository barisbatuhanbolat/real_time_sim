#pragma once
// ICH9 AHCI SATA controller (PCI 00:1f.2) with ATA disks and ATAPI drives.
//
// Mirrors QEMU's ich9-ahci closely enough for guest drivers written against
// it: 6 ports, 32 command slots, NCQ, 64-bit DMA, MSI or INTx (GSI 16).
// Port 0 can carry a disk image file; an empty ATAPI DVD drive sits on
// port 2 by default, as on a QEMU q35 machine.

#include "x86_devices.hpp"

#include <cstdio>
#include <string>

namespace rtos_sim::x86 {

class AhciHba : public Device, public TimedDevice {
public:
    static constexpr int PORTS = 6;

    explicit AhciHba(Machine& m);
    ~AhciHba() override;
    AhciHba(const AhciHba&) = delete;
    AhciHba& operator=(const AhciHba&) = delete;

    const char* name() const override { return "ahci"; }
    uint64_t read(Cpu* cpu, uint64_t offset, int size) override;
    void write(Cpu* cpu, uint64_t offset, int size, uint64_t value) override;
    uint64_t next_event() const override { return next_due_; }
    void advance(uint64_t now) override;

    // PCI function holding the command register and the MSI capability
    void set_pci_function(PciHost::Function* fn) { pci_ = fn; }
    bool attach_disk(int port, const std::string& path, bool read_only, std::string& error);
    void attach_cdrom(int port);

private:
    enum class Kind { None, Disk, Cdrom };
    struct Drive {
        Kind kind = Kind::None;
        std::FILE* file = nullptr;
        uint64_t sectors = 0;
        bool read_only = false;
        std::string serial;
        uint8_t sense_key = 0, asc = 0;   // ATAPI sense data
    };
    struct Port {
        uint32_t clb = 0, clbu = 0, fb = 0, fbu = 0, is = 0, ie = 0, cmd = 0, tfd = 0x7F, sig = 0xFFFFFFFFu,
                 ssts = 0, sctl = 0, serr = 0, sact = 0, ci = 0;
        uint8_t status = 0, error = 0;     // device task file
        bool init_d2h_sent = false;
        int busy_slot = -1;               // command being executed
        uint64_t due = UINT64_MAX;        // completion time of busy_slot
        bool ncq = false, pio = false;    // kind of the busy command
        int tag = 0;                      // NCQ tag
        uint32_t bytes = 0;               // bytes transferred by the busy command
        uint64_t ret_lba = 0;             // task file returned in the D2H FIS
        uint16_t ret_count = 0;
        Drive drive;
    };

    Machine& m_;
    PciHost::Function* pci_ = nullptr;
    uint32_t ghc_ = 0x80000000u, is_ = 0;
    Port port_[PORTS];
    uint64_t next_due_ = UINT64_MAX;
    bool irq_line_ = false;

    void reset_hba();
    void reset_port(int p);
    void update_ssts(int p);
    void write_port(int p, uint32_t reg, uint32_t v);
    void kick_engine(int p);
    void start_command(int p, int slot);
    void finish_command(int p);
    void update_next_due();
    void raise(int p, uint32_t bits);
    void update_irq(bool new_event);

    // FIS receive area
    uint64_t fis_base(const Port& pt) const { return (static_cast<uint64_t>(pt.fbu) << 32) | pt.fb; }
    void post_d2h(int p, bool irq);
    void post_pio_setup(int p, uint16_t count, bool irq);
    void post_sdb(int p, uint32_t tags);

    // command execution (returns bytes transferred)
    struct Prd { uint64_t addr; uint32_t len; };
    uint32_t execute_ata(int p, const uint8_t* cfis, uint64_t prdt, uint32_t prdtl, bool& ok);
    uint32_t execute_atapi(int p, const uint8_t* acmd, uint64_t prdt, uint32_t prdtl, bool& ok);
    uint32_t dma_out(uint64_t prdt, uint32_t prdtl, const uint8_t* data, uint32_t len);   // device -> memory
    uint32_t dma_in(uint64_t prdt, uint32_t prdtl, uint8_t* data, uint32_t len);          // memory -> device
    void identify_disk(const Drive& d, uint16_t* w) const;
    void identify_atapi(const Drive& d, uint16_t* w) const;
    void set_sense(int p, uint8_t key, uint8_t asc);
};

} // namespace rtos_sim::x86
