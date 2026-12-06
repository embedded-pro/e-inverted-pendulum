#pragma once

#include "services/ble/GattServerCharacteristicImpl.hpp"
#include <optional>

namespace ble
{
    bool Notify(const services::GattServerCharacteristicImpl& characteristic, infra::ConstByteRange data);

    class PendingResponse
    {
    public:
        explicit PendingResponse(services::GattServerCharacteristicImpl& characteristic);
        PendingResponse(const PendingResponse&) = delete;
        PendingResponse& operator=(const PendingResponse&) = delete;

        bool Pending() const;
        void Send(infra::ConstByteRange response);
        void Cancel();

    private:
        void TrySend();
        void Retry();

        services::GattServerCharacteristicImpl& characteristic;
        std::optional<infra::ConstByteRange> data;
        bool retryScheduled{ false };
    };
}
