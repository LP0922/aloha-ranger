window.Glod = {
  BaseIp: window.location.hostname,
  BasePort: window.location.port || (window.location.protocol === "https:" ? 443 : 80),
  RobotIp: window.location.hostname,
  RobotPort: 9090,
  RobotPort2: 9091,
};
