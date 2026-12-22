// XboxController.h  (header-only includes kept tiny)
#pragma once
#include <memory>

class XboxController {
 public:
  XboxController();
  ~XboxController();

  XboxController(XboxController&&) noexcept;
  XboxController& operator=(XboxController&&) noexcept;

  void update();
  void setDeadzone(double dz);
  void setAxisMap(int leftY_axis, int rightY_axis);

  double leftX() const;
  double rightX() const;
  double leftY() const;
  double rightY() const;
  bool isAvailable() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
