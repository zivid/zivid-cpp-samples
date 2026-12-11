#pragma once

#include "Zivid/CoreCAPI/Handles.h"

#include <Zivid/Zivid.h>

#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

namespace Zivid::CoreCAPI
{
    [[noreturn]] inline void abortOnContractViolation(std::string_view violation)
    {
        std::cerr << "Zivid C API contract violation: " << violation << std::endl;
        std::abort();
    }

    inline void requireEmptyErrorSlot(const zivid_error *const *outError)
    {
        if(outError == nullptr)
        {
            abortOnContractViolation("out_error must not be NULL");
        }
        if(*outError != nullptr)
        {
            abortOnContractViolation("*out_error must be NULL on entry, destroy the previous error first");
        }
    }

    template<typename Handle>
    auto deref(Handle *handle, std::string_view name) -> Handle &
    {
        if(handle == nullptr)
        {
            throw std::invalid_argument{ std::string{ name } + " must not be NULL" };
        }
        return *handle;
    }

    template<typename Handle, typename... Args>
    auto toOwnedHandle(Args &&...args) -> Handle *
    {
        return std::make_unique<Handle>(std::forward<Args>(args)...).release();
    }

    template<typename Function>
    auto translateExceptions(zivid_error **outError, Function function) noexcept -> decltype(function())
    {
        requireEmptyErrorSlot(outError);
        try
        {
            return function();
        }
        catch(const std::exception &e)
        {
            *outError = std::make_unique<zivid_error>(zivid_error{ Zivid::toString(e) }).release();
        }
        catch(...)
        {
            *outError = std::make_unique<zivid_error>(zivid_error{ "Unknown non-std::exception error" }).release();
        }
        return {};
    }
} // namespace Zivid::CoreCAPI
