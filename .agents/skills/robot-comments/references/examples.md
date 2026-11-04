# Comment examples

Good example (increadibly quick to get the most useful information, still fast to understand relevant detail):
```
/**
* Sets the mechanism position of the device in mechanism rotations.
* 
* @param newValue Value to set to. Units are in rotations.
* @param timeoutSeconds Maximum time to wait up to in seconds.
* @returns StatusCode of the set command
*/
ctre::phoenix::StatusCode SetPosition(units::angle::turn_t newValue, units::time::second_t timeoutSeconds)
```
Not everything needs this detail though. Also a good example (caveat is useful for a caller to know):
```
// Writes the whole config. Can be called again later, eg, to retune.
// Throws if the config names a different motor than this one was built with.
void ApplyConfig(const spark::FlexConfig& config);
```

Bad example (Doesn't explain the function, explains how the function works with info not relevant to the caller):
```
// DCMotor has no operator==. Its other fields are all derived from these five.
constexpr bool IsSameMotor(const frc::DCMotor& a, const frc::DCMotor& b);
```
