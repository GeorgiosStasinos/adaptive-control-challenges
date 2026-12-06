const dt = 0.002

function clipArr(arr,upper,lower){

  R = arr.length;
  C = arr[0].length;
  
  let newArray = new Array(C).fill(0).map(() => new Array(R).fill(0));
  
  for (let row = 0; row<R; row++){
    for (let col = 0; col<C; col++){
      //Clipped element
      newArray[row][col] = Math.min(Math.max(lower,arr[row][col]),upper);
      
    }
  }
  
  return newArray;
};

function clipNum(Num,upper,lower){

  return Math.min(Math.max(lower,Num),upper);
};

function transpose(arr){

  // Get the dimensions of arr
  let R = arr.length;
  let C = arr[0].length;
  
  // Create the transpoce matrix
  let newArray = new Array(C).fill(0).map(() => new Array(R).fill(0));
  
  for (let row = 0; row < C; row++){
  
    for (let col = 0; col < R; col++){
    
      newArray[row][col] = arr[col][row];
      
    }
  }
  
  return newArray;
};

function matmul(arr1,arr2){
  // It multiple 2 matrixes like this
  // output_arr = arr1@arr2

  // R : represent the number of rows of a matrix
  // C : repersent the numver of columns of a matrix
  
  // C1 == R2, essential for multiplication

  // Rows of arr1
  let R1 = arr1.length;
  // Cols of arr1
  let C1 = arr1[0].length;
  // Rows of arr2
  let R2 = arr2.length;
  // Cols of arr2
  let C2 = arr2[0].length;
  
  if (C1 != R2) {
    throw new Error("Missmatched dimensions in matmul");
  }
  
  let newArray = new Array(R1).fill(0).map(() => new Array(C2).fill(0));
  
  for (let row = 0; row < R1; row++){
  
    for (let col = 0; col < C2; col++){
    
      for (let idx = 0; idx < R2; idx++){
      
        newArray[row][col] += arr1[row][idx] * arr2[idx][col]; 
      }
    }
  }
  
  return newArray;
};

function matadd(arr1,arr2){
  
   // Rows of arr1
  let R1 = arr1.length;
  // Cols of arr1
  let C1 = arr1[0].length;
  // Rows of arr2
  let R2 = arr2.length;
  // Cols of arr2
  let C2 = arr2[0].length;
 
  if ((R1 != R2)||(C1 != C2)){

    throw new Error("Missmatched dimension in matadd");
    
  }
  
  let newArray = new Array(R1).fill(0).map(() => new Array(C1).fill(0));
  
  for (let row = 0; row < R1; row++){
  
    for (let col = 0; col < C1; col++){
    
      newArray[row][col] = arr1[row][col] + arr2[row][col];
    }
  }
  return newArray;
};

function MIT_RULE_2(gamma,M_filter,r,error ,yp){

  let dtheta1_dt = [[0]];
  let dtheta2_dt = [[0]];
  
  // The transpose matrix of r (reference input)
  let r_T = transpose(r);
  // r*error
  let term_1 = matmul(r_T,error); // need to be 1x1 matrix, we assume theta parameters is scalars
  
  // The transpose matrix of yp (output of the plant system | the actual system)
  let y = yp;
  let y_T = transpose(y);
  let term_2 = matmul(y_T,error);
  
  dtheta1_dt[0][0] = -gamma*M_filter[0][0]*term_1[0][0];

  dtheta2_dt[0][0] = gamma*M_filter[0][0]*term_2[0][0];
  
  return [[dtheta1_dt],[dtheta2_dt]];
};

function EulerIntegration(x, x_dot, dt){
  
  // Rows of arr1
  let R = x_dot.length;
  // Cols of arr1
  let C = x_dot[0].length;
  
  let newArray = new Array(R).fill(0).map(() => new Array(C).fill(0));
  
  for (let row = 0; row < R; row++){
    for (let col = 0; col < C; col++){
      newArray[row][col] = x_dot[row][col]*dt
    }
  }
  
  let X = [[0]];
  
  X = matadd(x,newArray);
  
  return X;
};

function Euler_2nd_Order_Intergration(x, x_dot, x_ddot, dt){

  let X = EulerIntegration(x,x_dot,dt);
  let X_dot = EulerIntegration(x_dot,x_ddot,dt);
  
  return [[X],[X_dot]];
}

// Cause the model referce is second order system
function Filter_2nd_ord(a1m,a0m,M_dot_filter,M_filter ){

  let M_ddot_filter = [[0]];
  
  M_ddot_filter[0][0] = -a1m*M_dot_filter[0][0] - a0m*M_filter[0][0] + a0m;
  return M_ddot_filter;
};

// Cause the model referce is second order system
function Filter_2nd_ord(a1m,a0m,M_dot_filter,M_filter ){

  let M_ddot_filter = [[0]];
  
  M_ddot_filter[0][0] = -a1m*M_dot_filter[0][0] - a0m*M_filter[0][0] + a0m;
  return M_ddot_filter;
};

// Variable area

// tf of x vel
var Avx = [[-1,0],[0,-1]];
var Bvx = [[1],[1]];
var Cvx = [[1,0]];
var Dvx = [[0]];
var x_vx = [[0],[0]];
var x_dot_vx = [[0],[0]];
var y_vx = [[0]];

// tf of y pos
var Ay = [[-1,0],[0,-1]];
var By = [[1],[1]];
var Cy = [[1,0]];
var Dy = [[0]];
var x_y = [[0],[0]];
var x_dot_y = [[0],[0]];
var y_y = [[0]];

// tf of y vel
var Avy = [[-1,0],[0,-1]];
var Bvy = [[1],[1]];
var Cvy = [[1,0]];
var Dvy = [[0]];
var x_vy = [[0],[0]];
var x_dot_vy = [[0],[0]];
var y_vy = [[0]];

// tf of pith
var Ap = [[-1,0],[0,-1]];
var Bp = [[1],[1]];
var Cp = [[1,0]];
var Dp = [[0]];
var x_p = [[0],[0]];
var x_dot_p = [[0],[0]];
var y_p = [[0]];


// Model reference parameteres for filter implementetion
var a0m = 1;
var a1m = 2;

// Theta parameter of adaptive control
var theta1_vx = [[0.005]];
var theta2_vx = [[0.005]];

var theta1_y = [[1]];
var theta2_y = [[1]];

var theta1_vy = [[0.02]];
var theta2_vy = [[0.02]];

var theta1_p = [[0.005]];
var theta2_p = [[0.005]];

// dtheta_dt parameters of adaptive control
var dtheta1_dt_vx = [[0]];
var dtheta2_dt_vx = [[0]];

var dtheta1_dt_y = [[0]];
var dtheta2_dt_y = [[0]];

var dtheta1_dt_vy = [[0]];
var dtheta2_dt_vy = [[0]]

var dtheta1_dt_p = [[0]];
var dtheta2_dt_p = [[0]];

// Filter parametes
var M_filter = [[1.0]];
var M_dot_filter = [[0.0]];
var M_ddot_filter = [[0.0]];
// --------------
// Reference input

var r = [[50],[350],[0,0],[0.0]] // It may need to be row vector
var add_attitude = 48;
var speed = 7.14
var i = 6;

// -------------

// MIT-Rule parameters
var gamma_vx = 0.00015;
let gamma_y = 0.0000008;
var gamma_vy = 0.5;
var gamma_p = 0.0005//0.0005//0.5;

// Error
var error = [[50],[350],[0],[0]];
var u = [[0],[0],[0],[0]];

function controlFunction(vehicle) {
  
  if (vehicle.y < 50*i){
    if (i > 0){
      r[0][0] = r[0][0] - speed;
      r[1][0] = r[1][0] - add_attitude;
      i = i - 1;
    }
  }
  
  // Vx Advance
  // Model State derivative
  x_dot_vx = matadd(matmul(Avx,x_vx), matmul(Bvx,[[r[0][0]]]));
  
  // Model output
  y_vx = matadd(matmul(Cvx,x_vx), matmul(Dvx,[[r[0][0]]]));
  
  // Integrating the state
  x_vx = EulerIntegration(x_vx, x_dot_vx, dt);
  // -----------------------------------------
  
  // Y Advance
  // Model State derivative
  x_dot_y = matadd(matmul(Ay,x_y), matmul(By,[[r[1][0]]]));
  
  // Model output
  y_y = matadd(matmul(Cy,x_y), matmul(Dy,[[r[1][0]]]));
  
  // Integrating the state
  x_y = EulerIntegration(x_y, x_dot_y, dt);
  // -----------------------------------------
  
    // VY Advance
  // Model State derivative
  x_dot_vy = matadd(matmul(Avy,x_vy), matmul(Bvy,[[r[2][0]]]));
  
  // Model output
  y_vy = matadd(matmul(Cvy,x_vy), matmul(Dvy,[[r[2][0]]]));
  
  // Integrating the state
  x_vy = EulerIntegration(x_vy, x_dot_vy, dt);
  // -----------------------------------------
  
  // P advance
  // Model State derivative
  x_dot_p = matadd(matmul(Ap,x_p), matmul(Bp,[[r[3][0]]]));
  
  // Model output
  y_p = matadd(matmul(Cp,x_p), matmul(Dp,[[r[3][0]]]));
  
  // Integrating the state
  x_p = EulerIntegration(x_p, x_dot_p, dt);
  // -----------------------------------------
  
  
  // ------------------------------------------
  // Updating the error
  error[0][0] = vehicle.vx - y_vx[0][0];
  error[1][0] = vehicle.y - y_y[0][0];
  error[2][0] = vehicle.vy - y_vy[0][0]
  error[3][0] = vehicle.pitch_rate - y_p[0][0];
  
  // Filter Implementation
  M_ddot_filter = Filter_2nd_ord(a1m,a0m,M_dot_filter,M_filter);

  // Integrating the filter
  let euler2_out = Euler_2nd_Order_Intergration(M_filter,M_dot_filter,M_ddot_filter,dt);
  
  // Updating the filter parameters
  M_filter = euler2_out[0][0];
  M_dot_filter = euler2_out[1][0];
  // ---------------------------------------------
  
  // MIT FOR VX
  // MIT - Rule Implementation
  let mit_out_vx = MIT_RULE_2(gamma_vx,M_filter,[[r[0][0]]],[[error[0][0]]],[[vehicle.vx]]);
  
  dtheta1_dt_vx = mit_out_vx[0][0];
  dtheta2_dt_vx = mit_out_vx[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1_vx = EulerIntegration(theta1_vx,dtheta1_dt_vx,dt);
  theta2_vx = EulerIntegration(theta2_vx,dtheta2_dt_vx,dt);
  // ---------------------------------------------
  
  // MIT FOR Y
  // MIT - Rule Implementation
  let mit_out_y = MIT_RULE_2(gamma_y,M_filter,[[r[1][0]]],[[error[1][0]]],[[vehicle.y]]);
  
  dtheta1_dt_y = mit_out_y[0][0];
  dtheta2_dt_y = mit_out_y[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1_y = EulerIntegration(theta1_y,dtheta1_dt_y,dt);
  theta2_y = EulerIntegration(theta2_y,dtheta2_dt_y,dt);
  // ---------------------------------------------
  
    // MIT FOR VY
  // MIT - Rule Implementation
  let mit_out_vy = MIT_RULE_2(gamma_vy,M_filter,[[r[2][0]]],[[error[2][0]]],[[vehicle.vy]]);
  
  dtheta1_dt_vy = mit_out_vy[0][0];
  dtheta2_dt_vy = mit_out_vy[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1_vy = EulerIntegration(theta1_vy,dtheta1_dt_vy,dt);
  theta2_vy = EulerIntegration(theta2_vy,dtheta2_dt_vy,dt);
  // ---------------------------------------------
  
  // MIT FOR P
  // MIT - Rule Implementation
  let mit_out_p = MIT_RULE_2(gamma_p,M_filter,[[r[3][0]]],[[error[3][0]]],[[vehicle.pitch_rate]]);
  
  dtheta1_dt_p = mit_out_p[0][0];
  dtheta2_dt_p = mit_out_p[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1_p = EulerIntegration(theta1_p,dtheta1_dt_p,dt);
  theta2_p = EulerIntegration(theta2_p,dtheta2_dt_p,dt);
  // ---------------------------------------------
  
  // Updating the control signal
  u[0][0] = theta1_vx[0][0]*r[0][0] - theta2_vx[0][0]*vehicle.vx;
  u[1][0] = theta1_y[0][0]*r[1][0] - theta2_y[0][0]*vehicle.y;
  u[2][0] = theta1_vy[0][0]*r[2][0] - theta2_vy[0][0]*vehicle.vy;
  u[3][0] = theta1_p[0][0]*r[3][0] - theta2_p[0][0]*vehicle.pitch_rate;
  
  

  // elevator: Angle in radian from -0.3 to 0.3
  // throttle: Fraction from 0.0 to 1.0
  // brake: Fraction from 0.0 to 1.0
  
  let K = [[-0.000003,0.0000000008,0.0018,0.02],[0.08,0.0000018,0.0005,0.003]]
  
  let elev = matmul(K,u)[0][0];
  let thro = matmul(K,u)[1][0];

  //console.log("------");
  //console.log(theta1_vx[0][0]);
  //console.log(theta2_vx[0][0]);
  //console.log(u[0][0]);
  //console.log(thro)
  //console.log("------");
  
  //console.log("------");
  //console.log(theta1_y[0][0]);
  //console.log(theta2_y[0][0]);
  //console.log(u[1][0]);
  //console.log(elev);
  //console.log(thro);
  //console.log("------");
  
  //console.log("------");
  //console.log(theta1_vy[0][0]);
  //console.log(theta2_vy[0][0]);
  //console.log(u[2][0]);
  //console.log(elev);
  //console.log(thro)
  //console.log("------");
  
  //console.log("------");
  //console.log(theta1_p[0][0]);
  //console.log(theta2_p[0][0]);
  //console.log(u[3][0]);
  //console.log("------");
  
  monitor("elev",elev);
  monitor("thro",thro);
  monitor("i",i);
  monitor("yref",r[1][0]);
  
  let elev_clipped = clipNum(elev,0.3,-0.3);
  let thro_clipped = clipNum(thro,1,0);
  let brake_clipped = clipNum(-thro,1,0);
  
  monitor("elevClipped",elev_clipped);
  monitor("throClipped",thro_clipped);
  
  return {elevator:elev_clipped, throttle:thro_clipped, brake:brake_clipped};
};
