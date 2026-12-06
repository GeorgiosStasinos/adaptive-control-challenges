var dt = 0.01;
var omega_n = 6; 
var zeta = 0.8;
var r = 0;

var m_hat = 1;        // Estimated mass
var theta_hat = Math.PI / 6; // Estimated slope angle
var gamma_m = 0.5;    // Adaptation rate for mass
var gamma_theta = 0.5; // Adaptation rate for slope angle

function controlFunction(block) {
    var position_error = block.x - r;
    var velocity_error = block.dx - 0;

    // Desired acceleration
    var desired_acc = -omega_n * omega_n * position_error - 2 * zeta * omega_n * velocity_error;

    // Adaptive control law
    var u = m_hat * 9.81 * Math.sin(theta_hat) + m_hat * desired_acc;

    // Parameter adaptation laws
    var adaptation_m = -gamma_m * position_error * desired_acc;
    var adaptation_theta = -gamma_theta * position_error * (m_hat * 9.81 * Math.cos(theta_hat));

    // Update adaptive parameters
    m_hat += adaptation_m * dt;
    theta_hat += adaptation_theta * dt;

    m_hat = Math.max(0.1, Math.min(m_hat, 10)); // Limit mass
    theta_hat = Math.max(0, Math.min(theta_hat, Math.PI / 2)); // Limit theta

    return u;
}
