#pragma once

#include <QJsonObject>
#include <QString>
#include <oleauto.h>
#include <wrl/client.h>
#include <cmath>
#include <initializer_list>
#include <stdexcept>

namespace RwsRoboguide {

class AutomationValue {
public:
    VARIANT value{};
    AutomationValue() = default;
    AutomationValue(const AutomationValue&) = delete;
    AutomationValue(AutomationValue&& other) noexcept : value(other.value) { VariantInit(&other.value); }
    ~AutomationValue() { VariantClear(&value); }
};

inline VARIANT smallInteger(short value)
{
    VARIANT result{};
    result.vt = VT_I2;
    result.iVal = value;
    return result;
}

class LiveController {
    using Dispatch = Microsoft::WRL::ComPtr<IDispatch>;
    struct Apartment {
        HRESULT result = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
        ~Apartment() { if (SUCCEEDED(result)) CoUninitialize(); }
    } apartment_;
    Dispatch robot_, cart_, joints_, clock_, speed_, speedClock_;

    static void check(HRESULT result, const char* operation)
    {
        if (FAILED(result))
            throw std::runtime_error(QString("FANUC COM %1 failed (0x%2)")
                .arg(QString::fromLatin1(operation)).arg(quint32(result), 8, 16, QLatin1Char('0')).toStdString());
    }

    // FRRobot Automation DISPIDs. IDispatch expects arguments in reverse order.
    static AutomationValue invoke(const Dispatch& object, DISPID member, WORD flags,
                                  std::initializer_list<VARIANT> reversed = {})
    {
        DISPPARAMS params{const_cast<VARIANT*>(reversed.begin()), nullptr, UINT(reversed.size()), 0};
        AutomationValue result;
        check(object->Invoke(member, IID_NULL, LOCALE_INVARIANT, flags, &params, &result.value, nullptr, nullptr),
              "Invoke");
        return result;
    }

    static Dispatch object(AutomationValue value)
    {
        Dispatch result;
        if (value.value.vt == VT_DISPATCH)
            result = value.value.pdispVal;
        else if (value.value.vt == VT_UNKNOWN && value.value.punkVal)
            check(value.value.punkVal->QueryInterface(IID_PPV_ARGS(&result)), "QueryInterface");
        if (!result) throw std::runtime_error("FANUC COM returned no Automation object");
        return result;
    }

    static double number(AutomationValue input)
    {
        AutomationValue converted;
        check(VariantChangeType(&converted.value, &input.value, 0, VT_R8), "numeric conversion");
        const auto value = converted.value.dblVal;
        if (!std::isfinite(value)) throw std::runtime_error("Non-finite FANUC controller value");
        return value;
    }

    static AutomationValue text(const QString& text)
    {
        AutomationValue result;
        result.value.vt = VT_BSTR;
        result.value.bstrVal = SysAllocStringLen(reinterpret_cast<const wchar_t*>(text.utf16()), UINT(text.size()));
        if (!result.value.bstrVal) throw std::bad_alloc();
        return result;
    }

    static Dispatch variable(const Dispatch& variables, const QString& path)
    {
        VARIANT missing{};
        missing.vt = VT_ERROR;
        missing.scode = DISP_E_PARAMNOTFOUND;
        const auto name = text(path);
        return object(invoke(variables, DISPID_VALUE, DISPATCH_PROPERTYGET, {missing, name.value}));
    }

    static double read(const Dispatch& variable)
    {
        invoke(variable, 252, DISPATCH_METHOD); // Refresh
        return number(invoke(variable, DISPID_VALUE, DISPATCH_PROPERTYGET));
    }

    static quint32 tick(double value)
    {
        if (value < -2147483648.0 || value > 4294967295.0 || std::trunc(value) != value)
            throw std::runtime_error("Invalid FANUC controller tick");
        return quint32(qint64(value));
    }

public:
    LiveController(const QString& endpoint, short group)
    {
        static const CLSID robotClass{0x6d7e3a01, 0x9ecc, 0x11d0, {0x94, 0xd5, 0x00, 0x20, 0xaf, 0x68, 0xf0, 0xa3}};
        check(apartment_.result, "CoInitializeEx");
        check(CoCreateInstance(robotClass, nullptr, CLSCTX_LOCAL_SERVER, IID_PPV_ARGS(&robot_)), "activation");
        const auto address = text(endpoint);
        invoke(robot_, 151, DISPATCH_METHOD, {address.value}); // Connect
        auto position = object(invoke(robot_, 102, DISPATCH_PROPERTYGET));
        cart_ = object(invoke(position, 202, DISPATCH_PROPERTYGET, {smallInteger(2), smallInteger(group)}));
        joints_ = object(invoke(position, 202, DISPATCH_PROPERTYGET, {smallInteger(0), smallInteger(group)}));
        const auto variables = object(invoke(robot_, 107, DISPATCH_PROPERTYGET));
        clock_ = variable(variables, "$FAST_CLOCK");
        speed_ = variable(variables, "$TCPPSPEED.$SPEED");
        speedClock_ = variable(variables, "$TCPPSPEED.$TIMESTAMP");
    }

    QJsonObject sample()
    {
        // cart.Refresh() publishes the Cartesian snapshot. The scalar property
        // reads below can take much longer and therefore cannot define the pose
        // timestamp. Bracket the refresh itself and keep the later clock only
        // as the outer capture interval.
        const auto controllerClockBefore = tick(read(clock_));
        invoke(cart_, 252, DISPATCH_METHOD);
        const auto cartRefreshClock = tick(read(clock_));
        invoke(joints_, 252, DISPATCH_METHOD);
        const auto cart = object(invoke(cart_, 203, DISPATCH_PROPERTYGET, {smallInteger(2)}));
        const auto joints = object(invoke(joints_, 203, DISPATCH_PROPERTYGET, {smallInteger(9)}));
        const auto axes = number(invoke(joints, 202, DISPATCH_PROPERTYGET));
        if (axes < 1 || axes > 9 || std::trunc(axes) != axes)
            throw std::runtime_error("Invalid FANUC joint count");
        QJsonObject position;
        const char* names[] = {"x", "y", "z", "w", "p", "r"};
        for (int i = 0; i < 6; ++i)
            position.insert(QString::fromLatin1(names[i]), number(invoke(cart, 301 + i, DISPATCH_PROPERTYGET)));
        for (short i = 1; i <= axes; ++i)
            position.insert(QString("j%1").arg(i), number(invoke(joints, DISPID_VALUE, DISPATCH_PROPERTYGET, {smallInteger(i)})));
        // Keep the predicted-speed read separate. It is diagnostic only and
        // must not define the Cartesian pose timestamp.
        const auto speedTimestampBefore = tick(read(speedClock_));
        const auto predictedSpeed = read(speed_);
        const auto speedTimestampAfter = tick(read(speedClock_));
        const auto controllerClockAfter = tick(read(clock_));
        const auto poseClock =
            (double(controllerClockBefore) + double(cartRefreshClock)) * 0.5;
        QJsonObject frame{{"source", "fanuc_frrobot_rpc"}, {"position", position},
                          {"controller_clock_raw", double(controllerClockBefore)},
                          {"controller_clock_end_raw", double(controllerClockAfter)},
                          {"controller_position_clock_mid_raw", poseClock},
                          {"controller_pose_clock_raw", poseClock},
                          {"controller_pose_clock_begin_raw", double(controllerClockBefore)},
                          {"controller_pose_clock_end_raw", double(cartRefreshClock)},
                          {"controller_pose_clock_source", "cart_refresh_interval_midpoint"},
                          {"controller_predicted_speed_mm_s", predictedSpeed},
                          {"controller_speed_clock_raw", double(speedTimestampBefore)},
                          {"controller_speed_clock_end_raw", double(speedTimestampAfter)}};
        return frame;
    }
};

} // namespace RwsRoboguide
