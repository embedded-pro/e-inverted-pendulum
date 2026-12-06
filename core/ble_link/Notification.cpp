#include "core/ble_link/Notification.hpp"
#include "infra/event/EventDispatcher.hpp"

namespace ble
{
    namespace
    {
        services::GattRequestStatus Update(const services::GattServerCharacteristicImpl& characteristic, infra::ConstByteRange data)
        {
            return static_cast<const services::GattServerCharacteristicOperationsObserver&>(characteristic).Subject().Update(characteristic, data);
        }
    }

    bool Notify(const services::GattServerCharacteristicImpl& characteristic, infra::ConstByteRange data)
    {
        return Update(characteristic, data) == services::GattRequestStatus::accepted;
    }

    PendingResponse::PendingResponse(services::GattServerCharacteristicImpl& characteristic)
        : characteristic(characteristic)
    {}

    bool PendingResponse::Pending() const
    {
        return data.has_value();
    }

    void PendingResponse::Send(infra::ConstByteRange response)
    {
        data = response;
        TrySend();
    }

    void PendingResponse::Cancel()
    {
        data = std::nullopt;
    }

    void PendingResponse::TrySend()
    {
        if (!data)
            return;

        if (Update(characteristic, *data) != services::GattRequestStatus::busy)
            data = std::nullopt;
        else if (!retryScheduled)
        {
            retryScheduled = true;
            infra::EventDispatcher::Instance().Schedule([this]()
                {
                    Retry();
                });
        }
    }

    void PendingResponse::Retry()
    {
        retryScheduled = false;
        TrySend();
    }
}
