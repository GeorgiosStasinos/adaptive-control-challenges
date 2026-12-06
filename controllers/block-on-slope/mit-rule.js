// Constant Variables
const g = 9.81; // Gravity acceleration
const pi = Math.PI; // The pi = 3.14...
const dt = 0.02; // Simulation step

class Model_Reference{

  // Representing in state space configuration we get
  constructor() {
    
    // Matlab
    // State Matrix
    this.A = [[0,1],[-1,-1]];
    
    // Input Matrix
    this.B = [[0],[1]];

    // Output Matrix
    this.C = [[1,0],[0,1]];

    // Feedforward Matrix
    this.D = [[0],[0]];
    
    // -------------------
    // State Parameters (Not working in plaintext)
    // Starting state
    this.x = [[-2],[0]]; // 2x1
    
    this.x_dot = [[0],[0]]; // 2x1

    this.y = [[0],[0]]; // 1x1

  }
  // Object printing
  greed(){
  
    console.log("Model_reference state space configuration\n");
    console.log("A :" + this.A);
    console.log("B :" + this.B);
    console.log("C :" + this.C);
    console.log("D :" + this.D);
  }
}
function create2DArray(R, C) {
    let newArray = [];
    for (let i = 0; i < R; i++) {
        let row = [];
        for (let j = 0; j < C; j++) {
            row.push(0);
        }
        newArray.push(row);
    }
    return newArray;
}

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
}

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
}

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
}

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
}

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
}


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
}

// Creating an instance of model reference
// To use the state space configuration
// Simple assingment not working
var m_ref = new Model_Reference();

// Model reference parameteres for filter implementetion
var a0m = 1;
var a1m = 1;

// Simulation parameters

// Theta parameter of adaptive control
var theta1 = [[0.05]];
var theta2 = [[0.05]];

var theta1_dx = [[0.05]];
var theta2_dx = [[0.05]];

// dtheta_dt parameters of adaptive control
var dtheta1_dt = [[0]];
var dtheta2_dt = [[0]];

var dtheta1dx_dt = [[0]];
var dtheta2dx_dt = [[0]];

// Filter parametes
var M_filter = [[1]];
var M_dot_filter = [[0.0]];
var M_ddot_filter = [[0.0]];
// --------------

// Filter parametes
var M_filterdx = [[1]];
var M_dot_filterdx = [[0.0]];
var M_ddot_filterdx = [[0.0]];
// --------------

// Reference signal
var r = [[0],[0]]; // its the position need the velocity too

// MIT-Rule parameters
var gamma = 27.8;
var gammadx = 17.95;


// Error
var error = [[0],[0]];
var u = [[0],[0]];
var out = 0.0; // The combined control inputs

// Is the real World Loop
function controlFunction(block)
{
  
  // Model State derivative
  m_ref.x_dot = matadd(matadd(matmul(m_ref.A,m_ref.x), matmul(m_ref.B,[[out]])),[[0],[-g*Math.sin(pi/4)]]);
  
  // Model output
  m_ref.y = matadd(matmul(m_ref.C,m_ref.x), matmul(m_ref.D,[[out]]));
  
  // Integrating the state
  m_ref.x = EulerIntegration(m_ref.x, m_ref.x_dot, dt);
  
  // ------------------------------------------
  // Updating the error
  error[0][0] = block.x - m_ref.y[0][0];
  error[1][0] = block.dx - m_ref.y[1][0];	

  
  // Filter Implementation
  M_ddot_filter = Filter_2nd_ord(a1m,a0m,M_dot_filter,M_filter);

  // Integrating the filter
  let euler2_out = Euler_2nd_Order_Intergration(M_filter,M_dot_filter,M_ddot_filter,dt);
  
  // Updating the filter parameters
  M_filter = euler2_out[0][0];
  M_dot_filter = euler2_out[1][0];
  
  // MIT - Rule Implementation
  let mit_out = MIT_RULE_2(gamma,M_filter,r,error,[[block.x],[block.dx]]);
  
  dtheta1_dt = mit_out[0][0];
  dtheta2_dt = mit_out[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1 = EulerIntegration(theta1,dtheta1_dt,dt);
  theta2 = EulerIntegration(theta2,dtheta2_dt,dt);
  
    // Filter Implementation
  M_ddot_filterdx = Filter_2nd_ord(a1m,a0m,M_dot_filterdx,M_filterdx);

  // Integrating the filter
  let euler2_outdx = Euler_2nd_Order_Intergration(M_filterdx,M_dot_filterdx,M_ddot_filterdx,dt);
  
  // Updating the filter parameters
  M_filterdx = euler2_outdx[0][0];
  M_dot_filterdx = euler2_outdx[1][0];
  
  // MIT - Rule Implementation
  let mit_outdx = MIT_RULE_2(gammadx,M_filterdx,r,error,[[block.x],[block.dx]]);
  
  dtheta1dx_dt = mit_outdx[0][0];
  dtheta2dx_dt = mit_outdx[1][0];
  
  // Integrating the dtheta_dt from MIT-Rule
  theta1_dx = EulerIntegration(theta1_dx,dtheta1dx_dt,dt);
  theta2_dx = EulerIntegration(theta2_dx,dtheta2dx_dt,dt);
  
  // Updating the control signal
  u[0][0] = theta1[0][0]*r[0][0] - theta2[0][0]*block.x;
  u[1][0] = theta1_dx[0][0]*r[0][0] - theta2_dx[0][0]*block.dx;
  
  out = u[0][0] + u[1][0];
  
    monitor('var',[block.T,block.x,block.dx]);
  const data = document.querySelector('#variableInfo').innerText;
console.log(data);
  
  return out;
}
