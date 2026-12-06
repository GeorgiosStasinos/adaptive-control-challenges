let m_hat = 500;
let J_hat = 200;
const gamma_m = 0.8;
const gamma_J = 0.8;

// **Controller Gains**
const g = 9.81;  
const k1 = 3.0;  // Velocity error gain
const k2 = 5.0;  // Acceleration error gain
const k3 = 4.0;  // Pitch error gain
const k4 = 6.0;  // Pitch rate error gain

function controlFunction(vehicle) {
    var r_speed = Math.max(5, 50 * (vehicle.y / 600));
    if(vehicle.y<50) r_speed = 0;
	let r_altitude = Math.max(0, vehicle.y - 1); 

    // Speed Control
    const z1 = vehicle.vx - r_speed;
    const alpha = -k1 * z1;
    const z2 = (alpha / m_hat) - g * Math.sin(vehicle.pitch) + k1 * z1;

    var u = m_hat * (-k2 * z2 - k1 * z1) + m_hat * g * Math.sin(vehicle.pitch);

    // Pitch Control
    let target_slope = (r_altitude - vehicle.y);
    if (vehicle.y < 50) target_slope = (r_altitude - vehicle.y) / 100;
    if (vehicle.y < 10) target_slope = 0.05;
    let r_pitch = Math.atan(target_slope);
    r_pitch = Math.max(-0.1, Math.min(0.1, r_pitch));

    const z3 = vehicle.pitch - r_pitch;
    const alpha2 = -k3 * z3;
    const z4 = vehicle.pitch_rate - alpha2;

    const Me = J_hat * (-k4 * z4 - k3 * z3);

    // Adaptive Laws
    m_hat += -gamma_m * z2 * (u / (m_hat * m_hat)) * 0.008;
    J_hat += -gamma_J * z4 * vehicle.pitch_rate * 0.008;

    m_hat = Math.max(100, Math.min(1000, m_hat));
    J_hat = Math.max(50, Math.min(500, J_hat));

    let brake = 0.0;
    if (vehicle.y < 5) brake = 0.8;  // Apply braking when near the ground
	console.log(vehicle.vx)
    return { throttle: u / (m_hat * g), elevator: Me / J_hat, brake };
}
