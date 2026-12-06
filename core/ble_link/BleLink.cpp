#include "core/ble_link/BleLink.hpp"
#include "core/ble_link/WireFormat.hpp"
#include "services/ble/GapAdvertisingData.hpp"

namespace ble
{
    namespace
    {
        infra::ConstByteRange Text(std::string_view text)
        {
            return infra::ConstByteRange{ reinterpret_cast<const uint8_t*>(text.data()), reinterpret_cast<const uint8_t*>(text.data() + text.size()) };
        }

        services::DeviceInformation Identity()
        {
            services::DeviceInformation information{};
            information.manufacturerName = Text(identity::manufacturer);
            information.modelNumber = Text(identity::model);
            information.firmwareRevision = Text(identity::firmwareVersion);
            information.softwareRevision = Text(identity::protocolVersion);
            return information;
        }
    }

    BleLink::BleLink(platform::Bluetooth& bluetooth, infra::BoundedConstString deviceName, safety::SafetySupervisor& supervisor, balance::BalanceControl& balanceControl, const telemetry::TelemetrySource& telemetry, const CalibrationAccess::Dependencies& calibration)
        : services::GapPeripheralObserver(bluetooth.Gap())
        , services::GattServerObserver(bluetooth.GattServer())
        , service(bluetooth.GattServer(), supervisor, balanceControl, telemetry, calibration)
        , deviceInformation(bluetooth.GattServer(), Identity())
    {
        deviceInformation.SetDeviceInformation(Identity());

        services::GapAdvertisementFormatter advertisementFormatter{ advertisement };
        advertisementFormatter.AppendFlags(services::GapAdvertisementFlags::leGeneralDiscoverableMode | services::GapAdvertisementFlags::brEdrNotSupported);
        advertisementFormatter.AppendCompleteLocalName(deviceName);

        std::array<services::AttAttribute::Uuid128, 1> serviceUuids{ uuid::robotControlService };
        services::GapAdvertisementFormatter scanResponseFormatter{ scanResponse };
        scanResponseFormatter.AppendListOfServicesUuid(infra::MakeRange(serviceUuids));

        Advertise();
    }

    BleLink::~BleLink()
    {
        services::GapPeripheralObserver::Detach();
    }

    bool BleLink::Connected() const
    {
        return state == services::GapPeripheralState::connected;
    }

    LinkReport BleLink::Report() const
    {
        return { state, services::GapPeripheralObserver::Subject().GetIdentityAddress().address, service.Mtu() };
    }

    void BleLink::StateChanged(services::GapPeripheralState newState)
    {
        const auto wasConnected = Connected();
        state = newState;

        if (newState == services::GapPeripheralState::connected)
            service.Connected();
        else if (newState == services::GapPeripheralState::standby)
        {
            if (wasConnected)
                service.Disconnected();

            Advertise();
        }
    }

    void BleLink::MaxAttMtuSizeChanged(uint16_t maxAttMtuSize)
    {
        service.AttMtuChanged(maxAttMtuSize);
    }

    void BleLink::Advertise()
    {
        auto& gap = services::GapPeripheralObserver::Subject();

        gap.SetAdvertisementData(infra::MakeRange(advertisement), [](services::GapPeripheral::Result) {});
        gap.SetScanResponseData(infra::MakeRange(scanResponse), [](services::GapPeripheral::Result) {});
        gap.Advertise(services::GapPeripheral::defaultAdvertisingParameters, [](services::GapPeripheral::Result) {});
    }
}
