// Adaptive Parameters
let m_hat = 500;  
let J_hat = 200;  
const gamma_m = 0.5;
const gamma_J = 0.5;  

// Constants
const g = 9.81;  
const omega_n = 5.;
const zeta = 1.2;  

function controlFunction(vehicle) {
    // Landing Altitude Reference
    let r_altitude = Math.max(0, 600 - (vehicle.vx * 10));  
    if (vehicle.y < 100) r_altitude = 0;  // Final reference

    // Landing Speed Reference
    let r_speed = Math.max(5, 50 - (600 - vehicle.y) * 0.08);  
    if (vehicle.y < 50) r_speed = 0;  // Stop after landing

    // Pitch Control
    let target_slope = (r_altitude - vehicle.y) / 20;  
    if (vehicle.y < 10) target_slope = 0.1;
    let r_pitch = Math.atan(target_slope);
    r_pitch = Math.max(-0.1, Math.min(0.1, r_pitch));

    // Errors
    const e_x = vehicle.vx - r_speed;
    const e_y = vehicle.y - r_altitude;
    const e_q = vehicle.pitch_rate;
    const e_pitch = vehicle.pitch - r_pitch;

    // Throttle Control: Gradually Reduce
    const ax_desired = - (omega_n * omega_n) * e_x - (2 * zeta * omega_n * vehicle.vx) + (r_speed - vehicle.vx) * 30.0;
    const Fx = m_hat * (ax_desired + g * Math.sin(vehicle.pitch));
    let throttle = Math.max(0.0, Math.min(1.0, Fx / (m_hat * g)));  

    // Elevator Control
    const L = m_hat * g * Math.cos(vehicle.pitch);
    const q_desired = -(omega_n * omega_n) * e_pitch - (2 * zeta * omega_n * e_q);
    const Me = J_hat * q_desired + L * 0.2;
    let elevator = Math.max(-0.1, Math.min(0.1, Me / J_hat));  

    // Adaptive Laws
    m_hat += gamma_m * e_x * (ax_desired - g * Math.sin(vehicle.pitch)) * 0.004;  
    J_hat += gamma_J * e_pitch * q_desired * 0.004;

    // Ensure estimates stay reasonable
    m_hat = Math.max(100, Math.min(1000, m_hat));
    J_hat = Math.max(50, Math.min(500, J_hat));

    console.log(J_hat);

    return { throttle, elevator, brake: vehicle.y < 5 ? 1.0 : 0.0 };
}
