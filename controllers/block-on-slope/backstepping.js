var m_hat = 1.0;
var sin_theta_hat = 0.2;
var gamma_m = 0.2;  // Adaptation gain for mass
var gamma_theta = 0.5;  // Adaptation gain for sin(theta)
var delta_t = 0.02;

var k1 = 3.0;  // Position control gain
var k2 = 5.0;  // Velocity control gain
var g = 9.8;

function controlFunction(block) {
    // State variables
    var x = block.x;     // Position
    var dx = block.dx;   // Velocity

    // Position error
    var z1 = x-0;

    // Virtual control
    var alpha = -k1 * z1;

    // Velocity error (z2)
    var z2 = dx - alpha;

    // Adaptive parameter
    m_hat += gamma_m * z2 * (-1 / Math.pow(m_hat, 2)) * delta_t;
    sin_theta_hat += gamma_theta * z2 * delta_t;

    var u = m_hat * (-k2 * z2 - k1 * dx) - m_hat * g * sin_theta_hat;
    return u;
}
