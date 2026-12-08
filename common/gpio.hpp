#ifndef MEP_COMMON_GPIO_HPP_
#define MEP_COMMON_GPIO_HPP_

#include <lgpio.h>

class Gpio {
public:
    enum Mode { Input, OutputLow, OutputHigh };

    Gpio(int handle, int pin, Mode mode)
        : handle_(handle), pin_(pin), ok_(false) {
        ok_ = Reconfigure(mode);
    }

    ~Gpio() {
        if (ok_) lgGpioFree(handle_, pin_);
    }

    Gpio(const Gpio&) = delete;
    Gpio& operator=(const Gpio&) = delete;

    bool Reconfigure(Mode mode) {
        if (ok_) {
            lgGpioFree(handle_, pin_);
            ok_ = false;
        }

        int result;
        if (mode == Input) {
            result = lgGpioClaimInput(handle_, 0, pin_);
        } else {
            result = lgGpioClaimOutput(
                handle_, 0, pin_, mode == OutputHigh ? 1 : 0
            );
        }

        ok_ = (result == 0);
        return ok_;
    }

    bool Set(int value) {
        return ok_ && lgGpioWrite(handle_, pin_, value ? 1 : 0) == 0;
    }

    int Get() const {
        return ok_ ? lgGpioRead(handle_, pin_) : -1;
    }

    bool ok() const { return ok_; }

private:
    int handle_;
    int pin_;
    bool ok_;
};

#endif
