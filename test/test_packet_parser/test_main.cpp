#include <unity.h>

#include <Arduino.h> // test/support stub with FakeStream
#include <RobotProtocol.h>

void setUp() {}
void tearDown() {}

static ControlPacket makeControl(int16_t base)
{
    ControlPacket pkt{};
    pkt.pid_enable = 0;
    for (int i = 0; i < 4; ++i) pkt.target_val[i] = static_cast<int16_t>(base + i);
    return pkt;
}

static void test_round_trip_single_packet()
{
    FakeStream s;
    ControlPacket tx = makeControl(100);
    sendPacket(s, tx);
    PacketParser<ControlPacket, 0xAA, 0x55> parser;
    ControlPacket rx{};
    TEST_ASSERT_TRUE(parser.readFrom(s, rx));
    TEST_ASSERT_EQUAL_INT16(103, rx.target_val[3]);
    TEST_ASSERT_EQUAL_UINT8(UART_PROTOCOL_VERSION, rx.version);
}

static void test_garbage_before_header_is_skipped()
{
    FakeStream s;
    s.writeByte(0x00);
    s.writeByte(0xAA); // lone first sync byte
    s.writeByte(0x13);
    ControlPacket tx = makeControl(7);
    sendPacket(s, tx);
    PacketParser<ControlPacket, 0xAA, 0x55> parser;
    ControlPacket rx{};
    TEST_ASSERT_TRUE(parser.readFrom(s, rx));
    TEST_ASSERT_EQUAL_INT16(7, rx.target_val[0]);
}

static void test_bad_checksum_and_wrong_version_are_dropped()
{
    PacketParser<ControlPacket, 0xAA, 0x55> parser;
    ControlPacket rx{};

    FakeStream bad;
    ControlPacket tx = makeControl(1);
    tx.checksum = calculateChecksum(tx);
    tx.target_val[0] ^= 0x01; // corrupt after the checksum was computed
    bad.write(reinterpret_cast<const uint8_t*>(&tx), sizeof(tx));
    TEST_ASSERT_FALSE(parser.readFrom(bad, rx));

    FakeStream old;
    ControlPacket v0 = makeControl(1);
    v0.version = UART_PROTOCOL_VERSION + 1;
    sendPacket(old, v0); // valid checksum, wrong version
    TEST_ASSERT_FALSE(parser.readFrom(old, rx));
}

static void test_packet_split_across_reads()
{
    FakeStream all;
    ControlPacket tx = makeControl(42);
    sendPacket(all, tx);
    PacketParser<ControlPacket, 0xAA, 0x55> parser;
    ControlPacket rx{};

    FakeStream part;
    for (int i = 0; i < 5; ++i) part.writeByte(static_cast<uint8_t>(all.read()));
    TEST_ASSERT_FALSE(parser.readFrom(part, rx));
    while (all.available() > 0) part.writeByte(static_cast<uint8_t>(all.read()));
    TEST_ASSERT_TRUE(parser.readFrom(part, rx));
    TEST_ASSERT_EQUAL_INT16(42, rx.target_val[0]);
}

static void test_dual_parser_demuxes_interleaved_packets()
{
    FakeStream s;
    ControlPacket c1 = makeControl(10);
    ArmCommandPacket a{};
    a.cmd = static_cast<uint8_t>(ArmCommandType::PICK);
    a.param1 = 18.5f;
    ControlPacket c2 = makeControl(20);
    sendPacket(s, c1);
    sendPacket(s, a);
    sendPacket(s, c2);

    DualPacketParser<ControlPacket, 0xAA, 0x55, ArmCommandPacket, 0xCC, 0x77> parser;
    ControlPacket outC{};
    ArmCommandPacket outA{};
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DualPacketResult::PACKET_A),
                            static_cast<uint8_t>(parser.readFrom(s, outC, outA)));
    TEST_ASSERT_EQUAL_INT16(10, outC.target_val[0]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DualPacketResult::PACKET_B),
                            static_cast<uint8_t>(parser.readFrom(s, outC, outA)));
    TEST_ASSERT_EQUAL_FLOAT(18.5f, outA.param1);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DualPacketResult::PACKET_A),
                            static_cast<uint8_t>(parser.readFrom(s, outC, outA)));
    TEST_ASSERT_EQUAL_INT16(20, outC.target_val[0]);
    TEST_ASSERT_EQUAL_UINT8(static_cast<uint8_t>(DualPacketResult::NONE),
                            static_cast<uint8_t>(parser.readFrom(s, outC, outA)));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_round_trip_single_packet);
    RUN_TEST(test_garbage_before_header_is_skipped);
    RUN_TEST(test_bad_checksum_and_wrong_version_are_dropped);
    RUN_TEST(test_packet_split_across_reads);
    RUN_TEST(test_dual_parser_demuxes_interleaved_packets);
    return UNITY_END();
}
