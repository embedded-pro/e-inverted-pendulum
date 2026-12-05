#include "core/ble_link/BleEndpoint.hpp"
#include "core/ble_link/BleLink.hpp"
#include "core/ble_link/WireFormat.hpp"
#include "core/ble_link/test/Mocks.hpp"
#include "core/platform_abstraction/test_doubles/PlatformMock.hpp"
#include "infra/timer/test_helper/ClockFixture.hpp"
#include "services/ble/GapAdvertisingData.hpp"
#include "services/ble/test_doubles/GapPeripheralMock.hpp"
#include "services/ble/test_doubles/GattServerMock.hpp"
#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace
{
    using Bytes = std::vector<uint8_t>;

    class BleLinkTest
        : public testing::Test
        , public infra::ClockFixture
    {
    public:
        BleLinkTest()
        {
            EXPECT_CALL(bluetooth, Gap()).WillRepeatedly(testing::ReturnRef(gap));
            EXPECT_CALL(bluetooth, GattServer()).WillRepeatedly(testing::ReturnRef(gattServer));
            EXPECT_CALL(gattServer, AddService(testing::_)).Times(2).WillRepeatedly([this](services::GattServerService& added)
                {
                    services.push_back(&added);

                    for (auto& characteristic : added.Characteristics())
                        characteristic.Attach(operations);
                });
            EXPECT_CALL(operations, Update(testing::_, testing::_)).WillRepeatedly([this](const services::GattServerCharacteristicOperationsObserver& characteristic, infra::ConstByteRange data)
                {
                    updates[&characteristic].assign(data.begin(), data.end());
                    return services::GattRequestStatus::accepted;
                });
            ExpectAdvertising();

            link.emplace(bluetooth, "inverted-pendulum", supervisor, balanceControl, telemetrySource, ble::CalibrationAccess::Dependencies{ calibration, sensing, estimation, actuation, odometry });
        }

        const services::GattServerService* Service(const services::AttAttribute::Uuid& type) const
        {
            for (auto* service : services)
                if (service->Type() == type)
                    return service;

            return nullptr;
        }

        std::string Published(const services::AttAttribute::Uuid& type)
        {
            const auto* deviceInformation = Service(services::uuid::deviceInformationService);

            if (deviceInformation == nullptr)
                return "<absent>";

            for (auto& characteristic : deviceInformation->Characteristics())
                if (characteristic.Type() == type)
                {
                    const auto& bytes = updates[&characteristic];
                    return { bytes.begin(), bytes.end() };
                }

            return "<absent>";
        }

        void ExpectAdvertising()
        {
            EXPECT_CALL(gap, SetAdvertisementData(testing::_, testing::_)).WillOnce([this](infra::ConstByteRange data, const auto&)
                {
                    advertisement.assign(data.begin(), data.end());
                    return services::GapRequestStatus::accepted;
                });
            EXPECT_CALL(gap, SetScanResponseData(testing::_, testing::_)).WillOnce([this](infra::ConstByteRange data, const auto&)
                {
                    scanResponse.assign(data.begin(), data.end());
                    return services::GapRequestStatus::accepted;
                });
            EXPECT_CALL(gap, Advertise(testing::_, testing::_)).WillOnce(testing::Return(services::GapRequestStatus::accepted));
        }

        void Connect()
        {
            EXPECT_CALL(supervisor, Current()).WillRepeatedly(testing::Return(safety::Mode::idle));
            EXPECT_CALL(supervisor, LatchedCause()).WillRepeatedly(testing::Return(safety::FaultCause::none));
            EXPECT_CALL(operations, Update(testing::_, testing::_)).WillRepeatedly(testing::Return(services::GattRequestStatus::accepted));
            gap.ChangeState(services::GapPeripheralState::connected);
        }

        void ChangeMtu(uint16_t mtu)
        {
            gattServer.NotifyObservers([mtu](auto& observer)
                {
                    observer.MaxAttMtuSizeChanged(mtu);
                });
        }

        testing::StrictMock<ble::BluetoothMock> bluetooth;
        testing::StrictMock<services::GapPeripheralMock> gap;
        testing::StrictMock<services::GattServerMock> gattServer;
        testing::StrictMock<services::GattServerCharacteristicOperationsMock> operations;
        testing::StrictMock<ble::SafetySupervisorMock> supervisor;
        testing::StrictMock<ble::BalanceControlMock> balanceControl;
        testing::StrictMock<ble::TelemetrySourceMock> telemetrySource;
        testing::StrictMock<ble::CalibrationMock> calibration;
        testing::StrictMock<ble::InertialSensingMock> sensing;
        testing::StrictMock<ble::AttitudeEstimationMock> estimation;
        testing::StrictMock<ble::MotionActuationMock> actuation;
        testing::StrictMock<ble::WheelOdometryMock> odometry;
        std::vector<services::GattServerService*> services;
        std::map<const services::GattServerCharacteristicOperationsObserver*, Bytes> updates;
        Bytes advertisement;
        Bytes scanResponse;
        std::optional<ble::BleLink> link;
    };
}

TEST_F(BleLinkTest, advertises_the_device_name_and_the_robot_control_service)
{
    const Bytes name{ 'i', 'n', 'v', 'e', 'r', 't', 'e', 'd', '-', 'p', 'e', 'n', 'd', 'u', 'l', 'u', 'm' };
    Bytes expectedAdvertisement{ 0x02, 0x01, 0x06, static_cast<uint8_t>(name.size() + 1), 0x09 };
    expectedAdvertisement.insert(expectedAdvertisement.end(), name.begin(), name.end());

    EXPECT_EQ(expectedAdvertisement, advertisement);
    ASSERT_EQ(18u, scanResponse.size());
    EXPECT_EQ(17, scanResponse[0]);
    EXPECT_EQ(0x07, scanResponse[1]);
    EXPECT_FALSE(link->Connected());
}

TEST_F(BleLinkTest, registers_the_robot_control_service_and_the_device_information_service)
{
    EXPECT_NE(nullptr, Service(ble::uuid::robotControlService));
    EXPECT_NE(nullptr, Service(services::uuid::deviceInformationService));
}

TEST_F(BleLinkTest, publishes_the_protocol_version_as_the_software_revision)
{
    EXPECT_EQ("1.0", Published(services::uuid::softwareRevision));
}

TEST_F(BleLinkTest, publishes_the_firmware_version_the_manufacturer_and_the_model)
{
    EXPECT_EQ(INVERTED_PENDULUM_BOT_FIRMWARE_VERSION, Published(services::uuid::firmwareRevision));
    EXPECT_EQ("embedded-pro", Published(services::uuid::manufacturerName));
    EXPECT_EQ("e-inverted-pendulum", Published(services::uuid::modelNumber));
}

TEST_F(BleLinkTest, device_information_is_readable_without_encryption)
{
    const auto* deviceInformation = Service(services::uuid::deviceInformationService);
    ASSERT_NE(nullptr, deviceInformation);

    for (const auto& characteristic : deviceInformation->Characteristics())
    {
        EXPECT_EQ(services::GattCharacteristic::PropertyFlags::read, characteristic.Properties());
        EXPECT_EQ(services::GattServerCharacteristic::PermissionFlags::none, characteristic.Permissions());
    }
}

TEST_F(BleLinkTest, a_connection_starts_the_service)
{
    Connect();

    EXPECT_TRUE(link->Connected());
}

TEST_F(BleLinkTest, a_disconnection_decays_motion_and_advertises_again)
{
    Connect();
    EXPECT_CALL(balanceControl, CancelMotion());
    ExpectAdvertising();

    gap.ChangeState(services::GapPeripheralState::standby);

    EXPECT_FALSE(link->Connected());
}

TEST_F(BleLinkTest, entering_advertising_changes_nothing)
{
    gap.ChangeState(services::GapPeripheralState::advertising);

    EXPECT_FALSE(link->Connected());
}

TEST_F(BleLinkTest, reports_an_advertising_link_with_the_identity_address)
{
    gap.ChangeState(services::GapPeripheralState::advertising);
    const hal::MacAddress address{ 0x34, 0x12, 0x26, 0xe1, 0x80, 0x00 };
    EXPECT_CALL(gap, GetIdentityAddress()).WillOnce(testing::Return(services::GapAddress{ address, services::GapDeviceAddressType::publicAddress }));

    const auto report = link->Report();

    EXPECT_EQ(services::GapPeripheralState::advertising, report.state);
    EXPECT_EQ(address, report.address);
    EXPECT_EQ(services::attDefaultMaxMtuSize, report.mtu);
}

TEST_F(BleLinkTest, reports_a_connected_link_with_the_mtu_the_client_exchanged)
{
    Connect();
    ChangeMtu(247);
    EXPECT_CALL(gap, GetIdentityAddress()).WillOnce(testing::Return(services::GapAddress{}));

    const auto report = link->Report();

    EXPECT_EQ(services::GapPeripheralState::connected, report.state);
    EXPECT_EQ(247, report.mtu);
}

TEST_F(BleLinkTest, a_disconnection_forgets_the_exchanged_mtu)
{
    Connect();
    ChangeMtu(247);
    EXPECT_CALL(balanceControl, CancelMotion());
    ExpectAdvertising();
    gap.ChangeState(services::GapPeripheralState::standby);
    EXPECT_CALL(gap, GetIdentityAddress()).WillOnce(testing::Return(services::GapAddress{}));

    EXPECT_EQ(services::attDefaultMaxMtuSize, link->Report().mtu);
}

namespace
{
    class BleEndpointTest
        : public testing::Test
        , public infra::ClockFixture
    {
    public:
        BleEndpointTest()
        {
            EXPECT_CALL(platform, StartBluetooth(testing::_, testing::_)).WillOnce([this](infra::BoundedConstString deviceName, const infra::Function<void(platform::Bluetooth&)>& onReady)
                {
                    startedName.assign(deviceName.begin(), deviceName.end());
                    radioReady = onReady;
                });

            endpoint.emplace(platform, "inverted-pendulum", supervisor, balanceControl, telemetrySource, ble::CalibrationAccess::Dependencies{ calibration, sensing, estimation, actuation, odometry });
        }

        testing::StrictMock<platform::PlatformMock> platform;
        testing::StrictMock<ble::BluetoothMock> bluetooth;
        testing::StrictMock<services::GapPeripheralMock> gap;
        testing::StrictMock<services::GattServerMock> gattServer;
        testing::StrictMock<services::GattServerCharacteristicOperationsMock> operations;
        testing::StrictMock<ble::SafetySupervisorMock> supervisor;
        testing::StrictMock<ble::BalanceControlMock> balanceControl;
        testing::StrictMock<ble::TelemetrySourceMock> telemetrySource;
        testing::StrictMock<ble::CalibrationMock> calibration;
        testing::StrictMock<ble::InertialSensingMock> sensing;
        testing::StrictMock<ble::AttitudeEstimationMock> estimation;
        testing::StrictMock<ble::MotionActuationMock> actuation;
        testing::StrictMock<ble::WheelOdometryMock> odometry;
        std::string startedName;
        infra::Function<void(platform::Bluetooth&)> radioReady;
        std::optional<ble::BleEndpoint> endpoint;
    };
}

TEST_F(BleEndpointTest, starts_the_radio_under_the_device_name)
{
    EXPECT_EQ("inverted-pendulum", startedName);
}

TEST_F(BleEndpointTest, reports_a_starting_radio_until_the_board_hands_back_the_peripheral)
{
    EXPECT_FALSE(endpoint->Report().has_value());
}

TEST_F(BleEndpointTest, builds_the_link_and_advertises_once_the_radio_is_ready)
{
    EXPECT_CALL(bluetooth, Gap()).WillRepeatedly(testing::ReturnRef(gap));
    EXPECT_CALL(bluetooth, GattServer()).WillRepeatedly(testing::ReturnRef(gattServer));
    EXPECT_CALL(gattServer, AddService(testing::_)).Times(2).WillRepeatedly([this](services::GattServerService& added)
        {
            for (auto& characteristic : added.Characteristics())
                characteristic.Attach(operations);
        });
    EXPECT_CALL(operations, Update(testing::_, testing::_)).WillRepeatedly(testing::Return(services::GattRequestStatus::accepted));
    EXPECT_CALL(gap, SetAdvertisementData(testing::_, testing::_)).WillOnce(testing::Return(services::GapRequestStatus::accepted));
    EXPECT_CALL(gap, SetScanResponseData(testing::_, testing::_)).WillOnce(testing::Return(services::GapRequestStatus::accepted));
    EXPECT_CALL(gap, Advertise(testing::_, testing::_)).WillOnce(testing::Return(services::GapRequestStatus::accepted));

    radioReady(bluetooth);

    EXPECT_CALL(gap, GetIdentityAddress()).WillOnce(testing::Return(services::GapAddress{}));
    const auto report = endpoint->Report();
    ASSERT_TRUE(report.has_value());
    EXPECT_EQ(services::GapPeripheralState::standby, report->state);
}
