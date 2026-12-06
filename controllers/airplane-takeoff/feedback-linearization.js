// Adaptive Parameters
let m_hat = 500;
let J_hat = 200;
const gamma_m = 0.8;
const gamma_J = 0.8;  

// Constants
const g = 9.81;  
const omega_n = 6.5;
const zeta = 1.5;  

function controlFunction(vehicle) {
    // Altitude Reference
    let r_altitude = 600;

    // Speed Reference
    let r_speed = 50;

    // Desired Pitch Angle
    const target_slope = (r_altitude - vehicle.y) / 150;
    let r_pitch = Math.atan(target_slope);
    r_pitch = Math.max(-0.2, Math.min(0.2, r_pitch));

    // Errors
    const e_x = vehicle.vx - r_speed;
    const e_y = vehicle.y - r_altitude;
    const e_q = vehicle.pitch_rate;
    const e_pitch = vehicle.pitch - r_pitch;

    // Throttle Control
    const ax_desired = - (omega_n * omega_n) * e_x - (2 * zeta * omega_n * vehicle.vx) + (r_speed - vehicle.vx) * 100;
    const Fx = m_hat * (ax_desired + g * Math.sin(vehicle.pitch));
    let throttle = Math.max(0.0, Math.min(1.0, Fx / (m_hat * g)));

    // Elevator Control
    const L = m_hat * g * Math.cos(vehicle.pitch);
    const q_desired = -(omega_n * omega_n) * e_pitch - (2 * zeta * omega_n * e_q);
    const Me = J_hat * q_desired + L * 0.4;
    let elevator = Math.max(-0.2, Math.min(0.2, Me / J_hat));  

    // Adaptive Laws
    m_hat += gamma_m * e_x * (ax_desired - g * Math.sin(vehicle.pitch)) * 0.008;
    J_hat += gamma_J * e_pitch * q_desired * 0.008;

    // Ensure estimates stay reasonable
    m_hat = Math.max(100, Math.min(1000, m_hat));
    J_hat = Math.max(50, Math.min(500, J_hat));
	if(vehicle.T<105.14) console.log(m_hat);

    return { throttle, elevator, brake: 0.0 };
}
