let m_hat = 500;
let J_hat = 200;  
const gamma_m = 0.8;  
const gamma_J = 0.8;  

// Controller Gains
const g = 9.81;
const k1 = 3.0;  // Velocity error gain
const k2 = 5.0;  // Acceleration error gain
const k3 = 4.0;  // Pitch error gain
const k4 = 6.0;  // Pitch rate error gain

function controlFunction(vehicle) {
    const r_speed = 50;  // Desired velocity
    const r_altitude = 600;  // Desired altitude

    // Speed Control
    const z1 = vehicle.vx - r_speed;
    const alpha = -k1 * z1;

    const z2 = (alpha / m_hat) - g * Math.sin(vehicle.pitch) + k1 * z1;

    var u = m_hat * (-k2 * z2 - k1 * z1) + m_hat * g * Math.sin(vehicle.pitch);

    // Pitch Control
    const target_slope = (r_altitude - vehicle.y) / 150;
    let r_pitch = Math.atan(target_slope);
    r_pitch = Math.max(-0.2, Math.min(0.2, r_pitch));

    const z3 = vehicle.pitch - r_pitch;
    const alpha2 = -k3 * z3;
    const z4 = vehicle.pitch_rate - alpha2;

    const Me = J_hat * (-k4 * z4 - k3 * z3);

    // Adaptive Laws
    m_hat += -gamma_m * z2 * (u / (m_hat * m_hat)) * 0.008;
    J_hat += -gamma_J * z4 * vehicle.pitch_rate * 0.008;

    m_hat = Math.max(100, Math.min(1000, m_hat));
    J_hat = Math.max(50, Math.min(500, J_hat));
	console.log(J_hat)
    return { throttle: u / (m_hat * g), elevator: Me / J_hat, brake: 0.0 };
}
