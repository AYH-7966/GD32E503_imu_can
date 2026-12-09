"""执行 Keil 生成的 ARM 代码；仅模拟寄存器握手，不模拟物理 CAN 总线。"""
import struct
import sys
import unittest
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tmp/test_deps"))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK

OUTPUT = 0x20008000
STOP = 0x0807FFF0
RCU = 0x40021000
CAN = 0x40015800
USART = 0x40004400
IMAGE_PATH = Path(os.environ.get("FIRMWARE_TEST_AXF", ROOT / "Project/Objects/gd32f503_template.axf"))


class Firmware:
    def __init__(self):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        for base, size in [(0x08000000, 0x80000), (0x20000000, 0x10000),
                           (0x40000000, 0x30000), (0xE0000000, 0x100000)]:
            self.cpu.mem_map(base, size)
        with IMAGE_PATH.open("rb") as stream:
            elf = ELFFile(stream)
            self.symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
            for segment in elf.iter_segments():
                if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                    self.cpu.mem_write(segment["p_vaddr"], segment.data())
        self.cpu.hook_add(UC_HOOK_MEM_READ, self.handshake)
        self.rx_commands = []
        self.rx_motor = []
        self.motor_word = 0
        self.cancel_pending = 0
        self.cancel_status = 0
        self.cpu.hook_add(UC_HOOK_MEM_WRITE, self.receive_release)
        # Keil 的 RW 初值放在 Flash，PT_LOAD 不会直接映射到 RAM。
        # 按镜像中的散装载表执行真实初始化函数，恢复上电变量初值并清零 BSS。
        for address in range(self.symbols["Region$$Table$$Base"], self.symbols["Region$$Table$$Limit"], 16):
            source, destination, length, initializer = struct.unpack("<4I", self.cpu.mem_read(address, 16))
            self.call(initializer, source, destination, length)

    def word(self, address):
        return struct.unpack("<I", self.cpu.mem_read(address, 4))[0]

    def write_word(self, address, value):
        self.cpu.mem_write(address, struct.pack("<I", value))

    def handshake(self, cpu, access, address, size, value, user_data):
        if address == RCU:
            control = self.word(RCU)
            for enable, stable in [(0, 1), (16, 17), (24, 25), (26, 27)]:
                if control & (1 << enable):
                    control |= 1 << stable
            self.write_word(RCU, control)
        elif address == RCU + 4:
            config = self.word(address)
            self.write_word(address, (config & ~12) | ((config & 3) << 2))
        elif address == CAN + 4:
            self.write_word(address, self.word(CAN) & 1)
        elif address == CAN + 8 and self.cancel_pending:
            # 仅释放收到取消请求的邮箱，保留其他邮箱的占用状态。
            for index in range(3):
                if self.cancel_pending & (0x80 << (8 * index)):
                    self.cancel_status |= 1 << (26 + index)
                    mailbox = CAN + 0x180 + 16 * index
                    self.write_word(mailbox, self.word(mailbox) & ~1)
            self.write_word(address, self.cancel_status)
            self.cancel_pending = 0
        elif address == CAN + 0x0C:
            self.write_word(address, len(self.rx_commands))
            if self.rx_commands:
                identifier, properties, data = self.rx_commands[0]
                self.write_word(CAN + 0x1B0, identifier)
                self.write_word(CAN + 0x1B4, properties)
                self.write_word(CAN + 0x1B8, data)
        elif address == CAN + 0x10:
            self.write_word(address, len(self.rx_motor))
            if self.rx_motor:
                identifier, properties, data = self.rx_motor[0]
                self.write_word(CAN + 0x1C0, identifier)
                self.write_word(CAN + 0x1C4, properties)
                self.motor_word = 0
        elif address == CAN + 0x1C8 and self.rx_motor:
            # FD 接收数据端口每读一次前进一个字，库函数读六字节时会连续读两次。
            data = self.rx_motor[0][2].ljust(64, b"\0")
            self.write_word(address, struct.unpack_from("<I", data, self.motor_word * 4)[0])
            self.motor_word += 1
        elif address == CAN + 0x1CC and self.rx_motor:
            # 经典帧用两个固定数据寄存器；六字节应答的最后两字节位于 DATA1。
            data = self.rx_motor[0][2].ljust(8, b"\0")
            self.write_word(address, struct.unpack_from("<I", data, 4)[0])

    def receive_release(self, cpu, access, address, size, value, user_data):
        # 模拟 FIFO 释放；不模拟总线 ACK 或物理波形。
        if address == CAN + 0x0C and value & 0x20 and self.rx_commands:
            self.rx_commands.pop(0)
        elif address == CAN + 0x10 and value & 0x20 and self.rx_motor:
            self.rx_motor.pop(0)
        elif address == CAN + 8 and value & 0x00808080:
            if not self.cancel_pending:
                self.cancel_status = self.word(address)
            self.cancel_pending |= value & 0x00808080

    def queue_control(self, value, identifier=0x0CF02D5A, length=1, extended=True, remote=False, fd=True, service_irq=True):
        frame_id = (identifier << 3) | 4 if extended else identifier << 21
        self.rx_commands.append((frame_id | (2 if remote else 0), length | (0xA0 if fd else 0), value))
        if service_irq:
            self.service_can_irq(0)

    def queue_motor_reply(self, identifier, data, extended=False, remote=False, fd=True, service_irq=True):
        frame_id = (identifier << 3) | 4 if extended else identifier << 21
        self.rx_motor.append((frame_id | (2 if remote else 0), len(data) | (0xA0 if fd else 0), data))
        if service_irq:
            self.service_can_irq(1)

    def service_can_irq(self, fifo):
        # 模拟已使能的接收中断：保留主循环上下文，使用独立测试栈；PRIMASK=1 时保持挂起。
        enabled = 2 if fifo == 0 else 0x10
        if not (self.word(CAN + 0x14) & enabled) or self.cpu.reg_read(UC_ARM_REG_PRIMASK):
            return
        context = self.cpu.context_save()
        self.call(f"CAN0_RX{fifo}_IRQHandler", stack_pointer=0x2000B000)
        self.cpu.context_restore(context)

    def serial_input(self, data):
        for byte in data:
            self.write_word(USART, 1 << 5)
            self.write_word(USART + 4, byte)
            # 使用独立测试栈，避免覆盖暂停中的 main 栈；调用者负责恢复 CPU 上下文。
            self.call("bsp_usart_irq_handler", stack_pointer=0x2000C000)

    def run_main(self, resume=False, instructions=100000):
        if not resume:
            self.cpu.reg_write(UC_ARM_REG_SP, 0x2000FFF0)
            self.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        address = self.cpu.reg_read(UC_ARM_REG_PC) if resume else self.symbols["main"]
        if resume and (self.rx_commands or self.rx_motor):
            # 若上一轮恰好暂停在临界区，先走到恢复中断的位置，再服务挂起的接收中断。
            for _ in range(1000):
                if not self.cpu.reg_read(UC_ARM_REG_PRIMASK):
                    break
                self.cpu.emu_start(address | 1, STOP, count=1)
                address = self.cpu.reg_read(UC_ARM_REG_PC)
            self.service_can_irq(0)
            self.service_can_irq(1)
        self.cpu.emu_start(address | 1, STOP, count=instructions)

    def call(self, name, *args, stack_pointer=0x2000FFF0):
        for register, value in zip([UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3], args):
            self.cpu.reg_write(register, value)
        self.cpu.reg_write(UC_ARM_REG_SP, stack_pointer)
        self.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        address = self.symbols[name] if isinstance(name, str) else name
        self.cpu.emu_start(address | 1, STOP, count=1000000)
        if self.cpu.reg_read(UC_ARM_REG_PC) != STOP:
            raise RuntimeError(f"{name} 未在指令上限内返回")
        result = self.cpu.reg_read(UC_ARM_REG_R0)
        # 真实 Cortex-M 会在退出临界区后处理中断；模型在函数返回后服务同样的挂起事件。
        if isinstance(name, str) and not name.startswith("CAN0_RX"):
            if self.rx_commands:
                self.service_can_irq(0)
            if self.rx_motor:
                self.service_can_irq(1)
        return result

    def feed(self, data):
        result = []
        for byte in data:
            count = self.call("yesense_receive_byte", byte, OUTPUT)
            for index in range(count):
                block = bytes(self.cpu.mem_read(OUTPUT + 16 * index, 16))
                result.append((struct.unpack_from("<I", block)[0], block[5:5 + block[4]]))
        return result


def packet(payload, tid=1):
    checked = struct.pack("<HB", tid, len(payload)) + payload
    first = second = 0
    for byte in checked:
        first = (first + byte) & 255
        second = (second + first) & 255
    return b"\x59\x53" + checked + bytes([first, second])


def item(identifier, *values):
    data = struct.pack("<" + "i" * len(values), *values)
    return bytes([identifier, len(data)]) + data


class FirmwareTests(unittest.TestCase):
    def setUp(self):
        self.f = Firmware()

    def test_production_image_excludes_motor_modules(self):
        motor_symbols = [name for name in self.f.symbols
                         if name.startswith(('encos_', 'g_encos_'))]
        self.assertEqual(motor_symbols, [])
        self.assertNotIn('bsp_canfd_send_classic_standard', self.f.symbols)
        self.assertNotIn('bsp_canfd_cancel_standard', self.f.symbols)
        self.assertNotIn('g_canfd_rx1_count', self.f.symbols)

    def test_production_boot_never_sends_motor_queries_or_current(self):
        self.tx_setup()
        self.f.run_main()
        # 跨过旧查询和电流测试的触发时间，再检查长时间运行和计数回绕。
        for tick in [1000, 5000, 6000, 120000, 0xFFFFFFFF, 0]:
            self.f.write_word(self.f.symbols['tick_ms'], tick)
            self.f.run_main(resume=True)
            self.assertEqual(self.submitted, [], msg=f'tick={tick}')
        # 正式版仍可通过原有命令启动 IMU，发出的只能是 FD+BRS 扩展帧。
        self.f.queue_control(1)
        context = self.f.cpu.context_save()
        self.f.serial_input(packet(item(0x10, 0, 0, 0)))
        self.f.cpu.context_restore(context)
        self.f.run_main(resume=True)
        self.assertEqual([entry[:2] for entry in self.submitted],
                         [((0x0CF02D59 << 3) | 5, 0xA6)])
        self.f.queue_control(0)
        self.f.run_main(resume=True)
        self.assertEqual(len(self.submitted), 1)

    def test_production_motor_receive_disabled_imu_command_still_works(self):
        self.f.call('SystemInit')
        self.assertEqual(self.f.call('bsp_canfd_init'), 1)
        # 只启用过滤器 0 和 FIFO0 接收；标准帧不再进入电机处理路径。
        self.assertEqual(self.f.word(CAN + 0x21C), 1)
        self.assertEqual(self.f.word(CAN + 0x14) & 0x12, 0x02)
        self.f.queue_motor_reply(11, bytes.fromhex('A0 03 00 00 00 00'), fd=False)
        self.assertEqual(self.f.word(self.f.symbols['g_canfd_rx0_count']), 0)
        self.f.queue_control(1)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols['g_canfd_forward_enabled'], 1), b'\1')
        self.assertEqual(self.f.word(self.f.symbols['g_canfd_rx0_count']), 1)

    def test_four_messages_and_checksum_wrap(self):
        payload = item(0x10, -1000000, 0, 1000000)
        payload += item(0x20, -1000000, 0, 1000000)
        payload += item(0x40, -1000000, 0, 1000000)
        payload += item(0x41, -1000000, 0, 1000000, 500000)
        result = self.f.feed(packet(payload, tid=60000))
        self.assertEqual(result, [
            (0x0CF02D59, bytes.fromhex("9c7c007d647d")),
            (0x0CF02A59, ((511872 | (512000 << 20) | (512128 << 40))).to_bytes(8, "little")),
            (0x0CF02959, bytes.fromhex("807c007d807d")),
            (0x0CF03059, bytes.fromhex("0000fe7ffdfffebf")),
        ])
        self.assertEqual(self.f.word(self.f.symbols["g_yesense_valid_frames"]), 1)

    def test_bad_checksum_and_noise_resynchronize(self):
        good = packet(item(0x10, 0, 0, 0))
        bad = bytearray(good)
        bad[-1] ^= 1
        self.assertEqual(self.f.feed(b"\x00\x59\x59\x00" + bad + good),
                         [(0x0CF02D59, bytes.fromhex("007d007d007d"))])
        self.assertGreater(self.f.word(self.f.symbols["g_yesense_checksum_errors"]), 0)

    def test_payload_headers_are_not_frame_boundaries(self):
        payload = b"\x01\x02\x59\x53" + item(0x40, 0, 0, 0)
        self.assertEqual(self.f.feed(packet(payload)),
                         [(0x0CF02959, bytes.fromhex("007d007d007d"))])

    def test_bad_tlv_is_rejected_without_partial_output(self):
        malformed = [item(0x10, 0, 0, 0) + b"\x41\x10\x00", b"\x10\x04\x00\x00\x00\x00", b"\x01"]
        for payload in malformed:
            self.assertEqual(self.f.feed(packet(payload)), [])
        self.assertEqual(self.f.word(self.f.symbols["g_yesense_format_errors"]), 3)
        self.assertEqual(self.f.word(self.f.symbols["g_yesense_valid_frames"]), 0)

    def test_maximum_payload_and_empty_payload(self):
        self.assertEqual(self.f.feed(packet(b"\x60\xfd" + bytes(253))), [])
        self.assertEqual(self.f.feed(packet(b"")), [])
        self.assertEqual(len(self.f.feed(packet(item(0x10, 0, 0, 0)))), 1)

    def test_duplicate_fields_keep_latest_and_missing_are_not_reused(self):
        payload = item(0x10, 0, 0, 0) + item(0x10, 1000000, 1000000, 1000000)
        self.assertEqual(self.f.feed(packet(payload)), [(0x0CF02D59, bytes.fromhex("647d647d647d"))])
        self.assertEqual(self.f.feed(packet(b"\x60\x01\x00")), [])

    def test_clipping_and_negative_values(self):
        result = self.f.feed(packet(item(0x10, -2147483648, 2147483647, -320000000) +
                                    item(0x40, -2147483648, 2147483647, -250000000) +
                                    item(0x41, -2147483648, 2147483647, 0, 1000000)))
        self.assertEqual(result[0], (0x0CF02D59, bytes.fromhex("000037fa0000")))
        self.assertEqual(result[1], (0x0CF02959, bytes.fromhex("000000fb0000")))
        self.assertEqual(result[2], (0x0CF03059, bytes.fromhex("0000fdfffe7ffdff")))

    def test_loss_reset_discards_partial_frame(self):
        frame = packet(item(0x10, 0, 0, 0))
        self.f.feed(frame[:10])
        self.f.call("yesense_reset")
        self.assertEqual(len(self.f.feed(frame)), 1)

    def test_clock_and_can_register_configuration(self):
        self.f.call("SystemInit")
        self.f.call("SystemCoreClockUpdate")
        self.assertEqual(self.f.word(self.f.symbols["SystemCoreClock"]), 170000000)
        self.assertEqual(self.f.call("bsp_canfd_init"), 1)
        nominal = self.f.word(CAN + 0x1C)
        data = self.f.word(CAN + 0x2C)
        bs1 = ((nominal >> 16) & 15) | (((nominal >> 10) & 7) << 4)
        bs2 = ((nominal >> 20) & 7) | (((nominal >> 13) & 3) << 3)
        self.assertEqual((bs1 + 1, bs2 + 1, (nominal & 1023) + 1), (74, 10, 1))
        self.assertEqual((((data >> 16) & 15) + 1, ((data >> 20) & 7) + 1, (data & 1023) + 1), (14, 2, 1))
        self.assertEqual(85000000 // (1 + 74 + 10), 1000000)
        self.assertEqual(85000000 // (1 + 14 + 2), 5000000)
        self.assertAlmostEqual(75 / 85, 15 / 17)
        self.assertEqual(self.f.word(CAN + 0x20) & 0x1D, 0x11)
        self.assertEqual(self.f.word(CAN + 0x28), 15 << 8)

    def test_usart_config_and_ring_overflow(self):
        self.f.call("SystemInit")
        self.f.write_word(0x40010820, 0xFFFFFFFF)
        self.f.call("bsp_usart_init")
        self.assertEqual((self.f.word(0x40010820) >> 8) & 255, 0)
        divider = self.f.word(USART + 8)
        self.assertLess(abs(85000000 / divider / 460800 - 1), 0.003)
        for index in range(1024):
            self.f.write_word(USART, 1 << 5)
            self.f.write_word(USART + 4, index & 255)
            self.f.call("bsp_usart_irq_handler")
        self.assertEqual(self.f.word(self.f.symbols["g_usart_rx_overflows"]), 1)
        self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 0xFFFFFFFF)
        self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 0)

    def test_can_extended_id_fd_brs_and_mailbox_backpressure(self):
        self.f.call("SystemInit")
        self.assertEqual(self.f.call("bsp_canfd_init"), 1)
        self.assertEqual(self.f.word(0x40010C24) & 255, 0x11)
        self.f.feed(packet(item(0x10, -1000000, 0, 1000000)))
        # 邮箱忙时返回，不覆盖邮箱，也不进入等待循环。
        self.f.write_word(CAN + 8, 0)
        self.assertEqual(self.f.call("bsp_canfd_send", OUTPUT), 0)
        self.f.write_word(CAN + 8, 1 << 26)
        written = []
        def record(cpu, access, address, size, value, user_data):
            if address == CAN + 0x188:
                written.append(value)
        hook = self.f.cpu.hook_add(UC_HOOK_MEM_WRITE, record)
        self.assertEqual(self.f.call("bsp_canfd_send", OUTPUT), 1)
        self.f.cpu.hook_del(hook)
        self.assertEqual(self.f.word(CAN + 0x180), (0x0CF02D59 << 3) | 5)
        self.assertEqual(self.f.word(CAN + 0x184), 0xA6)
        self.assertEqual(written, [0x7D007C9C, 0x00007D64])
        self.f.write_word(CAN + 0x18, 1 << 2)
        self.assertEqual(self.f.call("bsp_canfd_send", OUTPUT), 0)

    def test_usart_ring_wrap_preserves_order(self):
        for index in range(1300):
            self.f.write_word(USART, 1 << 5)
            self.f.write_word(USART + 4, index & 255)
            self.f.call("bsp_usart_irq_handler")
            self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 1)
            self.assertEqual(bytes(self.f.cpu.mem_read(OUTPUT, 1)), bytes([index & 255]))
        self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 0)
        self.f.write_word(USART, 1 << 5)
        self.f.write_word(USART + 4, 0xA5)
        self.f.call("bsp_usart_irq_handler")
        self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 1)
        self.assertEqual(bytes(self.f.cpu.mem_read(OUTPUT, 1)), b"\xA5")
        self.f.write_word(USART, (1 << 5) | (1 << 3))
        self.f.call("bsp_usart_irq_handler")
        self.assertEqual(self.f.word(self.f.symbols["g_usart_rx_errors"]), 1)
        self.assertEqual(self.f.call("bsp_usart_read_byte", OUTPUT), 0xFFFFFFFF)

    def test_valid_snapshot_survives_errors_and_partial_next_frame(self):
        serial = packet(item(0x10, -1000000, 0, 1000000), tid=1234)
        expected = self.f.feed(serial)
        def snapshot():
            address = self.f.symbols["g_yesense_last_frame_length"]
            length = struct.unpack("<H", self.f.cpu.mem_read(address, 2))[0]
            return bytes(self.f.cpu.mem_read(self.f.symbols["g_yesense_last_frame"], length))
        self.assertEqual(snapshot(), serial)
        count = self.f.cpu.mem_read(self.f.symbols["g_yesense_last_can_count"], 1)[0]
        self.assertEqual(count, 1)
        block = bytes(self.f.cpu.mem_read(self.f.symbols["g_yesense_last_can_messages"], 16))
        self.assertEqual((struct.unpack_from("<I", block)[0], block[5:5+block[4]]), expected[0])
        bad = bytearray(serial)
        bad[-1] ^= 1
        self.assertEqual(self.f.feed(bad), [])
        self.assertEqual(snapshot(), serial)
        self.f.call("yesense_reset")
        self.f.feed(serial[:10])
        self.assertEqual(snapshot(), serial)
        self.f.call("yesense_reset")
        empty = packet(b"", tid=1235)
        self.f.feed(empty)
        self.assertEqual(snapshot(), empty)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_yesense_last_can_count"], 1)[0], 0)

    def test_maximum_frame_snapshot(self):
        serial = packet(b"\x60\xfd" + bytes(range(253)))
        self.f.feed(serial)
        self.assertEqual(struct.unpack("<H", self.f.cpu.mem_read(self.f.symbols["g_yesense_last_frame_length"], 2))[0], 262)
        self.assertEqual(bytes(self.f.cpu.mem_read(self.f.symbols["g_yesense_last_frame"], 262)), serial)

    def test_main_boot_silent_without_can_peer(self):
        # 上电未收到启动命令时，即使邮箱可用，也只解析串口而不提交 CAN 数据。
        self.f.call("SystemInit")
        payload = item(0x10, 0, 0, 0) + item(0x20, 0, 0, 0)
        payload += item(0x40, 0, 0, 0) + item(0x41, 1000000, 0, 0, 0)
        first, second = packet(payload, tid=1), packet(payload, tid=2)
        for byte in first + second:
            self.f.write_word(USART, 1 << 5)
            self.f.write_word(USART + 4, byte)
            self.f.call("bsp_usart_irq_handler")
        self.f.write_word(CAN + 8, 7 << 26)
        def occupy_mailbox(cpu, access, address, size, value, user_data):
            if address in [CAN + 0x180, CAN + 0x190, CAN + 0x1A0] and value & 1:
                index = (address - CAN - 0x180) // 16
                self.f.write_word(CAN + 8, self.f.word(CAN + 8) & ~(1 << (26 + index)))
        self.f.cpu.hook_add(UC_HOOK_MEM_WRITE, occupy_mailbox)
        self.f.cpu.reg_write(UC_ARM_REG_SP, 0x2000FFF0)
        self.f.cpu.reg_write(UC_ARM_REG_LR, STOP | 1)
        self.f.cpu.emu_start(self.f.symbols["main"] | 1, STOP, count=100000)
        # 等待两帧均解析完成，不让新增主循环工作量改变本测试的固定指令预算假设。
        for _ in range(10):
            if self.f.word(self.f.symbols["g_yesense_valid_frames"]) == 2:
                break
            self.f.run_main(resume=True, instructions=10000)
        # 邮箱没有发送完成事件，用于模拟持续占用，不代表已经模拟实际 ACK 或总线波形。
        self.assertEqual(self.f.word(self.f.symbols["g_yesense_valid_frames"]), 2)
        self.assertEqual(self.f.word(self.f.symbols["g_canfd_submitted"]), 0)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1)[0], 0)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_init_failed"], 1)[0], 0)

    def test_control_filter_and_command_validation(self):
        self.f.call("SystemInit")
        self.assertEqual(self.f.call("bsp_canfd_init"), 1)
        self.assertEqual(self.f.word(CAN + 0x240), (0x0CF02D5A << 3) | 4)
        self.assertEqual(self.f.word(CAN + 0x244), 0xFFFFFFFC)
        self.assertEqual(self.f.word(CAN + 0x21C) & 1, 1)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1), b"\0")
        cases = [({}, 1, 1), ({"fd": False}, 0, 0), ({}, 2, -1),
                 ({"identifier": 0x0CF02D59}, 1, -1), ({"length": 0}, 1, -1),
                 ({"length": 2}, 1, -1), ({"remote": True}, 1, -1),
                 ({"identifier": 0x123, "extended": False}, 1, -1)]
        for options, value, expected in cases:
            with self.subTest(options=options, value=value):
                previous = self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1)[0]
                self.f.queue_control(value, **options)
                actual = self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1)[0]
                self.assertEqual(actual, previous if expected < 0 else expected)
                self.assertEqual(self.f.rx_commands, [])

    def test_main_start_stop_while_mailboxes_busy_and_restart(self):
        self.f.call("SystemInit")
        self.f.write_word(CAN + 8, 7 << 26)
        submitted = []
        canceled = []
        def record(cpu, access, address, size, value, user_data):
            if address in [CAN + 0x180, CAN + 0x190, CAN + 0x1A0] and value & 1:
                index = (address - CAN - 0x180) // 16
                submitted.append(value >> 3)
                self.f.write_word(CAN + 8, self.f.word(CAN + 8) & ~(1 << (26 + index)))
            elif address == CAN + 8 and value == 0x00808080:
                canceled.append(value)
        self.f.cpu.hook_add(UC_HOOK_MEM_WRITE, record)
        self.f.run_main()
        submitted.clear()
        self.f.queue_control(1)
        self.f.run_main(resume=True, instructions=10000)
        payload = item(0x10, 0, 0, 0) + item(0x20, 0, 0, 0)
        payload += item(0x40, 0, 0, 0) + item(0x41, 1000000, 0, 0, 0)
        # 调用串口 ISR 会改变 CPU 上下文，保存并恢复后再继续主循环。
        context = self.f.cpu.context_save()
        self.f.serial_input(packet(payload))
        self.f.cpu.context_restore(context)
        self.f.run_main(resume=True)
        self.assertEqual(submitted, [0x0CF02D59, 0x0CF02A59, 0x0CF02959])
        self.f.queue_control(0)
        self.f.run_main(resume=True)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1)[0], 0)
        self.assertEqual(len(canceled), 1)
        # 停止后继续接收解析，重启时不补发第四条旧报文。
        context = self.f.cpu.context_save()
        self.f.serial_input(packet(payload, tid=2))
        self.f.cpu.context_restore(context)
        self.f.run_main(resume=True)
        self.assertEqual(self.f.word(self.f.symbols["g_yesense_valid_frames"]), 2)
        self.f.queue_control(1)
        self.f.run_main(resume=True)
        self.assertEqual(len(submitted), 3)
        context = self.f.cpu.context_save()
        self.f.serial_input(packet(item(0x10, 0, 0, 0), tid=3))
        self.f.cpu.context_restore(context)
        self.f.run_main(resume=True)
        self.assertEqual(submitted, [0x0CF02D59, 0x0CF02A59, 0x0CF02959, 0x0CF02D59])
        self.assertEqual(self.f.word(self.f.symbols["g_canfd_submitted"]), 4)

    def tx_setup(self):
        self.f.call("SystemInit")
        self.assertEqual(self.f.call("bsp_canfd_init"), 1)
        self.f.write_word(CAN + 8, 7 << 26)
        self.submitted = []
        self.canceled = []
        def record(cpu, access, address, size, value, user_data):
            if address in [CAN + 0x180, CAN + 0x190, CAN + 0x1A0] and value & 1:
                if not self.f.word(address) & 1:
                    index = (address - CAN - 0x180) // 16
                    self.submitted.append((value, self.f.word(address + 4), self.f.word(address + 8)))
                    self.f.write_word(CAN + 8, self.f.word(CAN + 8) & ~(1 << (26 + index)))
            elif address == CAN + 8 and value & 0x00808080:
                self.canceled.append(value)
        self.f.cpu.hook_add(UC_HOOK_MEM_WRITE, record)

    def test_can_interrupt_vectors_enable_and_drain(self):
        self.f.call("SystemInit")
        enables = []
        def record(cpu, access, address, size, value, user_data):
            if address == 0xE000E100:
                enables.append(value)
        self.f.cpu.hook_add(UC_HOOK_MEM_WRITE, record)
        self.assertEqual(self.f.call("bsp_canfd_init"), 1)
        for index in [0]:
            name = f"CAN0_RX{index}_IRQHandler"
            self.assertEqual(self.f.word(0x08000000 + 4 * (36 + index)), self.f.symbols[name] | 1)
            self.assertTrue(any(value & (1 << (20 + index)) for value in enables))
        self.assertEqual(self.f.word(CAN + 0x14) & 0x12, 0x02)
        self.assertFalse(any(value & (1 << 21) for value in enables))
        for value in [1, 0, 1]:
            self.f.queue_control(value, service_irq=False)
        self.f.service_can_irq(0)
        self.assertEqual(self.f.rx_commands, [])
        self.assertEqual(self.f.word(self.f.symbols["g_canfd_rx0_count"]), 3)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1), b"\1")
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_stop_requested"], 1), b"\1")

    def test_stop_then_start_before_main_keeps_stop_latched(self):
        self.tx_setup()
        self.f.run_main()
        self.submitted.clear()
        self.f.queue_control(1)
        payload = item(0x10, 0, 0, 0) + item(0x20, 0, 0, 0)
        payload += item(0x40, 0, 0, 0) + item(0x41, 1000000, 0, 0, 0)
        context = self.f.cpu.context_save()
        self.f.serial_input(packet(payload))
        self.f.cpu.context_restore(context)
        self.f.run_main(resume=True)
        self.assertEqual(len(self.submitted), 3)  # 第四条 IMU 报文仍在软件批次中。
        self.f.queue_control(0)
        self.f.queue_control(1)
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_stop_requested"], 1), b"\1")
        self.f.run_main(resume=True)
        self.assertEqual(len(self.submitted), 3)  # 旧的第四条不能在重启后补发。
        self.assertEqual(self.canceled, [0x00808080])
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_forward_enabled"], 1), b"\1")
        self.assertEqual(self.f.cpu.mem_read(self.f.symbols["g_canfd_stop_requested"], 1), b"\0")


if __name__ == "__main__":
    unittest.main(verbosity=2)
