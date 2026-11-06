
This page presents the example code of parameter identification and initial-state estimation for three simple nonlinear systems in the form,
<div align="center">

$$\dot{x}( t) =f( x( t) ,u(t),\theta ),$$

$$y( t) =g( x( t) ,u(t),\theta ),$$

</div>

using `Spline-MHE` where:
* $x(t)\in \mathbb{R}^{n_{x}}$ is the $n_{x}$ dimensional state vector,
* $y(t)\in \mathbb{R}^{n_{y}}$ is the $n_{y}$ dimensional output vector, and
* $\theta \in \mathbb{R}^{n_{\theta }}$ is the $n_{\theta}$ dimensional model parameter vector.


<details>
  <summary><b>Lorenz System</b></summary>

# Lorenz Multiple Parameter Identification

The Lorenz system considered in this example is defined as,

<div align="center">

$${\dot{x} }_1 (t)=\theta_1 (x_2 (t)-x_1 (t)),$$

$${\dot{x} }_2 (t)=x_1 (t)(\theta_2 -x_3 (t))-x_2 (t),$$

$${\dot{x} }_3 (t)=x_1 (t)x_2 (t)-\theta_3 x_3 (t),$$

$$y(t)=x_1 (t),$$

</div>

where the states $x(t)\in {\mathbb{R}}^3$ and the parameters $\theta \in {\mathbb{R}}^3$ . In this example the underlying true system is initialized at initial states $x^{\star } (0)=[-2.5;-0.5;20]$ and parameters $\theta^{\star } =[10;28;8/3]$ characterizing the true system as chaotic. The goal of this example is to use Spline\-MHE algorithm to use the true model output $y(t)=x_1 (t)$ corrupted with Gaussian noise to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ .

### Generate Noisy Data

The following code generates and plots the output trajectory from the true model and corrupts it with Gaussian noise:

```matlab
clear
global iteration_data Sol;
addpath("Support_Functions\");

T = 10; % simulation time
N = 1000; % number of time step intervals
dt = T/N; % time step size

n_x = 3;
n_y = 1;
n_theta = 3;

% True Initial condition and parameter values
x0_star = [-2.5;-0.5;20];
theta_star = [10;28;8/3];

true_param = {x0_star,theta_star};

% Simulate true model
[x_star,y_star,Y_hat] = Lorenz_sim(true_param,N,dt,10,true); % SNR=10
```
<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lorenz/Support_Functions/Lorenz_multipleParamID_media/figure_0.png" width="100%">
</div>

### Initialize Spline\-MHE

For initializing the Spline\-MHE algorithm, the initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate of noisy data ${{\hat{Y} }}^{est}$ , along with the hyperparameter choices are required. Here the initial $x(0)$ and $\theta$ are arbitrarily chosen by linearly scaling $x^{\star } (0)$ and $\theta^{\star }$ using scaling factors $r_x$ and $r_{\theta }$ . The Spline\-MHE hyperparameter can then be selected based on the heuristics presented in the paper. For demonstration purposes, the hyperparameter choices for number of moving horizons $n_h =1$ , number of multiple shooting spline segments over a horizon $n_s =20$ , spline order $n_p =3$ , number of knots per spline segment $n_{\tau } =8$ , the set of intermediate constraint points $\mathcal{K}$ , and a weighting matrix ${W=I}$ are chosen for this example. The smoothing spline estimate ${{\hat{Y} }}^{est} ={\big(\Phi \Phi_{\lambda ,\delta }^{\dagger} {{\hat{Y} }}^{\top }\big)}^{\top }$ of the noisy data for $\Phi_{\lambda ,\delta }^{\dagger} ={\big(\Phi^{\top } \Phi +\lambda \Phi^{(\delta )\top } \Phi^{(\delta )} \big)}^{-1} \Phi^{\top }$ is obtained by first finding a minimizing value of the smoothness factor $\lambda$ for a chosen spline derivative order $\delta$ using a Generalized Cross\-Validation (GCV) scheme. The following code initializes the Spline\-MHE algorithm:

```matlab
% Initial state and parameter Scaling factors 
r_x = 2;
r_theta = 2;

x0_init = x0_star*r_x; % x(0) initial guess
theta_init = theta_star*r_theta; % theta initial guess

% Spline-MHE hyperparameter selection
nh = 1; % number of moving horizons
ns = 20; % number of multiple-shooting spline segments per horizon

np = 3; % spline order
n_tau = 8; % number of spline knots

%(Note: ns*nh must be a multiple of N)
Ns = N/(ns*nh); % number of discrete points within a spline segment

Kappa = ceil(linspace(1,Ns,(np+(n_tau-2)))); % Intermediate constraint point set

% Smoothing spline estimate using GCV for lambda
delta = 2; % spline derivative order
[lambda,Y_hat_est] = GCV(Y_hat,delta,np*2,n_tau*10,N,dt,true);
```
<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lorenz/Support_Functions/Lorenz_multipleParamID_media/figure_1.png" width="60%">
</div>

### Solve Spline\-MHE

The initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate ${{\hat{Y} }}^{est}$ , and the Spline\-MHE hyperparameter choices can now be used to solve the Spline\-MHE NLP to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ . The following code solves the Spline\-MHE NLP:

```matlab
Sol = SplineMHE_Lorenz(x0_init,theta_init,Y_hat_est,delta,Kappa,N,dt,ns,nh,np,n_tau)
```

```matlabTextOutput
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  | 115.00ms (  3.59ms) 114.23ms (  3.57ms)        32
       nlp_f  |  13.00ms (342.11us)  17.22ms (453.11us)        38
       nlp_g  |   9.00ms (236.84us)   8.47ms (222.79us)        38
  nlp_grad_f  |  27.00ms (818.18us)  23.48ms (711.42us)        33
  nlp_hess_l  | 254.00ms (  8.19ms) 252.97ms (  8.16ms)        31
   nlp_jac_g  |  87.00ms (  2.64ms)  86.58ms (  2.62ms)        33
       total  | 761.00ms (761.00ms) 761.27ms (761.27ms)         1
```
| | |Horizon-1|
|:--:|:--:|:--:|
|1| x*(0)|[-2.5531;-0.4111;19.0338]|
|2| θ*|[9.9125;27.4779;2.7031]|
|3| Convergence Cost|0.0430|
|4| Solver Iterations|31|
|5| NLP Construction Time (s)|0.4700|
|6| NLP Solve Time (s)|0.7613|


The following code animates the solver iterations:

```matlab
animate_Lorenz(iteration_data,x_star,y_star,Y_hat,N,dt,nh,ns,n_x,n_y);
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lorenz/Support_Functions/Lorenz_multipleParamID_media/figure_2.png" width="100%">
</div>

</details>



<details>
  <summary><b>Van der Pol System</b></summary>



# Van der Pol Parameter Identification

The Van der Pol system considered in this example is defined as,

<div align="center">

$${\dot{x} }_1 (t)=x_2 (t),$$

$${\dot{x} }_2 (t)=-x_1 (t)+\theta_1 (1-x_1^2 (t))x_2 (t),$$

$$y(t)=x_1 (t)x_2 (t),$$

</div>

where the states $x(t)\in {\mathbb{R}}^2$ and the parameters $\theta \in {\mathbb{R}}^1$ . In this example the underlying true system is initialized at initial states $x^{\star } (0)=[1;2.5]$ and parameters $\theta^{\star } =[0.5]$. The goal of this example is to use Spline\-MHE algorithm to use the true model output $y(t)=x_1 (t)x_2 (t)$ corrupted with Gaussian noise to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ .

### Generate Noisy Data

The following code generates and plots the output trajectory from the true model and corrupts it with Gaussian noise:

```matlab
clear
global iteration_data Sol;
addpath("Support_Functions\");

T = 10; % simulation time
N = 1000; % number of time step intervals
dt = T/N; % time step size

n_x = 2;
n_y = 1;
n_theta = 1;

% True Initial condition and parameter values
x0_star = [1;2.5];
theta_star = [0.5];

true_param = {x0_star,theta_star};

% Simulate true model
[x_star,y_star,Y_hat] = VanderPol_sim(true_param,N,dt,10,true); % SNR=10
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Vander_Pol/Support_Functions/VanderPol_ParamID_media/figure_0.png" width="100%">
</div>

### Initialize Spline\-MHE

For initializing the Spline\-MHE algorithm, the initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate of noisy data ${{\hat{Y} }}^{est}$ , along with the hyperparameter choices are required. Here the initial $x(0)$ and $\theta$ are arbitrarily chosen by linearly scaling $x^{\star } (0)$ and $\theta^{\star }$ using scaling factors $r_x$ and $r_{\theta }$ . The Spline\-MHE hyperparameter can then be selected based on the heuristics presented in the paper. For demonstration purposes, the hyperparameter choices for number of moving horizons $n_h =5$ , number of multiple shooting spline segments over a horizon $n_s =2$ , spline order $n_p =2$ , number of knots per spline segment $n_{\tau } =8$ , the set of intermediate constraint points $\mathcal{K}$ , and weighting matrix ${W=I}$ and ${\bar{W} =10I}$ are chosen for this example. The smoothing spline estimate ${{\hat{Y} }}^{est} ={\big(\Phi \Phi_{\lambda ,\delta }^{\dagger} {{\hat{Y} }}^{\top } \big)}^{\top }$ of the noisy data for $\Phi_{\lambda ,\delta }^{\dagger} ={\big(\Phi^{\top } \Phi +\lambda \Phi^{(\delta )\top } \Phi^{(\delta )} \big)}^{-1} \Phi^{\top }$ is obtained by first finding a minimizing value of the smoothness factor $\lambda$ for a chosen spline derivative order $\delta$ using a Generalized Cross\-Validation (GCV) scheme. The following code initializes the Spline\-MHE algorithm:

```matlab
% Initial state and parameter Scaling factors 
r_x = 3;
r_theta = 2;

x0_init = x0_star*r_x; % x(0) initial guess
theta_init = theta_star*r_theta; % theta initial guess

% Spline-MHE hyperparameter selection
nh = 5; % number of moving horizons
ns = 2; % number of multiple-shooting spline segments per horizon

np = 2; % spline order
n_tau = 8; % number of spline knots

%(Note: ns*nh must be a multiple of N)
Ns = N/(ns*nh); % number of discrete points within a spline segment

Kappa = ceil(linspace(1,Ns,(np+(n_tau-2)))); % Intermediate constraint point set

% Smoothing spline estimate using GCV for lambda
delta = 1; % spline derivative order
[lambda,Y_hat_est] = GCV(Y_hat,delta,np*2,n_tau*4,N,dt,true);
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Vander_Pol/Support_Functions/VanderPol_ParamID_media/figure_1.png" width="60%">
</div>

### Solve Spline\-MHE

The initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate ${{\hat{Y} }}^{est}$ , and the Spline\-MHE hyperparameter choices can now be used to solve the Spline\-MHE NLP to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ . The following code solves the Spline\-MHE NLP:

```matlab
Sol = SplineMHE_VanderPol(x0_init,theta_init,Y_hat_est,delta,Kappa,N,dt,ns,nh,np,n_tau)
```

```matlabTextOutput
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |  64.00ms (  4.57ms)  65.49ms (  4.68ms)        14
       nlp_f  |   1.00ms ( 52.63us) 871.00us ( 45.84us)        19
       nlp_g  |   1.00ms ( 52.63us) 597.00us ( 31.42us)        19
  nlp_grad_f  |        0 (       0)   1.12ms ( 74.80us)        15
  nlp_hess_l  |  14.00ms (  1.08ms)  11.43ms (879.23us)        13
   nlp_jac_g  |   3.00ms (200.00us)   3.28ms (218.47us)        15
       total  | 108.00ms (108.00ms) 108.18ms (108.18ms)         1
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |   5.00ms (  1.00ms)   4.73ms (945.60us)         5
       nlp_f  |        0 (       0) 203.00us ( 40.60us)         5
       nlp_g  |        0 (       0) 142.00us ( 28.40us)         5
  nlp_grad_f  |   1.00ms (166.67us) 372.00us ( 62.00us)         6
  nlp_hess_l  |   2.00ms (500.00us)   2.42ms (606.25us)         4
   nlp_jac_g  |   2.00ms (333.33us) 964.00us (160.67us)         6
       total  |  18.00ms ( 18.00ms)  17.70ms ( 17.70ms)         1
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |  12.00ms (  1.50ms)  12.00ms (  1.50ms)         8
       nlp_f  |   1.00ms (125.00us) 670.00us ( 83.75us)         8
       nlp_g  |   2.00ms (250.00us) 425.00us ( 53.12us)         8
  nlp_grad_f  |        0 (       0) 869.00us ( 96.56us)         9
  nlp_hess_l  |   6.00ms (857.14us)   4.77ms (681.43us)         7
   nlp_jac_g  |   1.00ms (111.11us)   2.37ms (263.78us)         9
       total  |  35.00ms ( 35.00ms)  34.81ms ( 34.81ms)         1
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |   5.00ms (  1.00ms)   4.88ms (976.20us)         5
       nlp_f  |        0 (       0) 230.00us ( 46.00us)         5
       nlp_g  |        0 (       0) 147.00us ( 29.40us)         5
  nlp_grad_f  |        0 (       0) 412.00us ( 68.67us)         6
  nlp_hess_l  |   2.00ms (500.00us)   2.49ms (622.75us)         4
   nlp_jac_g  |        0 (       0)   1.01ms (169.00us)         6
       total  |  16.00ms ( 16.00ms)  16.00ms ( 16.00ms)         1
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |   7.00ms (  1.40ms)   7.15ms (  1.43ms)         5
       nlp_f  |   1.00ms (200.00us) 243.00us ( 48.60us)         5
       nlp_g  |        0 (       0) 170.00us ( 34.00us)         5
  nlp_grad_f  |        0 (       0) 506.00us ( 84.33us)         6
  nlp_hess_l  |   4.00ms (  1.00ms)   2.42ms (604.75us)         4
   nlp_jac_g  |   2.00ms (333.33us)   1.30ms (216.00us)         6
       total  |  20.00ms ( 20.00ms)  20.72ms ( 20.72ms)         1
```
| | |Horizon-1|Horizon-2|Horizon-3|Horizon-4|Horizon-5|
|:--:|:--:|:--:|:--:|:--:|:--:|:--:|
|1| x*(0)|[1.0065;2.4737]|[1.3158;-1.1794]|[-1.9575;-0.3637]|[-0.0684;2.0277]|[1.7092;-0.8138]|
|2| θ*|0.5063|0.5724|0.4840|0.5111|0.4608|
|3| Convergence Cost|0.0032|0.0014|8.3879e-04|3.2765e-04|0.0019|
|4| Solver Iterations|13|4|7|4|4|
|5| NLP Construction Time (s)|0.0701|0.0701|0.0701|0.0701|0.0701|
|6| NLP Solve Time (s)|0.1082|0.0177|0.0348|0.0160|0.0207|


The following code animates the solver iterations:

```matlab
animate_VanderPol(iteration_data,x_star,y_star,Y_hat,N,dt,nh,ns,n_x,n_y);
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Vander_Pol/Support_Functions/VanderPol_ParamID_media/figure_2.png" width="100%">
</div>

</details>


<details>
  <summary><b>Lotka Volterra System</b></summary>


# Lotka\-Volterra Multiple Parameter Identification

The Lotka\-Volterra system considered in this example is defined as,

<div align="center">

$${\dot{x} }_1 (t)=\theta_1 x_1 (t)-\theta_2 x_1 (t)x_2 (t),$$

$${\dot{x} }_2 (t)=-\theta_3 x_2 (t)+\theta_4 x_1 (t)x_2 (t),$$

$$y(t)=x_1 (t)x_2 (t),$$

</div>

where the states $x(t)\in {\mathbb{R}}^2$ and the parameters $\theta \in {\mathbb{R}}^4$ . In this example the underlying true system is initialized at initial states $x^{\star } (0)=[3;5]$ and parameters $\theta^{\star } =[1.5;1;3;1]$ . The goal of this example is to use Spline\-MHE algorithm to use the true model output $y(t)=x_1 (t)x_2 (t)$ corrupted with Gaussian noise to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ .

### Generate Noisy Data

The following code generates and plots the output trajectory from the true model and corrupts it with Gaussian noise:

```matlab
clear
global iteration_data Sol;
addpath("Support_Functions\");

T = 10; % simulation time
N = 1000; % number of time step intervals
dt = T/N; % time step size

n_x = 2;
n_y = 1;
n_theta = 4;

% True Initial condition and parameter values
x0_star = [3;5];
theta_star = [1.5;1;3;1];

true_param = {x0_star,theta_star};

% Simulate true model
[x_star,y_star,Y_hat] = Volterra_sim(true_param,N,dt,10,true); % SNR=10
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lotka_Volterra/Support_Functions/Volterra_multipleParamID_media/figure_0.png" width="100%">
</div>

### Initialize Spline\-MHE

For initializing the Spline\-MHE algorithm, the initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate of noisy data ${{\hat{Y} }}^{est}$ , along with the hyperparameter choices are required. Here the initial $x(0)$ and $\theta$ are arbitrarily chosen by linearly scaling $x^{\star } (0)$ and $\theta^{\star }$ using scaling factors $r_x$ and $r_{\theta }$ . The Spline\-MHE hyperparameter can then be selected based on the heuristics presented in the paper. For demonstration purposes, the hyperparameter choices for number of moving horizons $n_h =1$ , number of multiple shooting spline segments over a horizon $n_s =20$ , spline order $n_p =3$ , number of knots per spline segment $n_{\tau } =8$ , the set of intermediate constraint points $\mathcal{K}$ , and weighting matrix ${W=0.1I}$ and ${\bar{W} =20I}$ are chosen for this example. The smoothing spline estimate ${{\hat{Y} }}^{est} ={\big(\Phi \Phi_{\lambda ,\delta }^{\dagger} {{\hat{Y} }}^{\top } \big)}^{\top }$ of the noisy data for $\Phi_{\lambda ,\delta }^{\dagger} ={\big(\Phi^{\top } \Phi +\lambda \Phi^{(\delta )\top } \Phi^{(\delta )} \big)}^{-1} \Phi^{\top }$ is obtained by first finding a minimizing value of the smoothness factor $\lambda$ for a chosen spline derivative order $\delta$ using a Generalized Cross\-Validation (GCV) scheme. The following code initializes the Spline\-MHE algorithm:

```matlab
% Initial state and parameter Scaling factors 
r_x = 2;
r_theta = 2;

x0_init = x0_star*r_x; % x(0) initial guess
theta_init = theta_star*r_theta; % theta initial guess

% Spline-MHE hyperparameter selection
nh = 1; % number of moving horizons
ns = 20; % number of multiple-shooting spline segments per horizon

np = 3; % spline order
n_tau = 8; % number of spline knots

%(Note: ns*nh must be a multiple of N)
Ns = N/(ns*nh); % number of discrete points within a spline segment

Kappa = ceil(linspace(1,Ns,(np+(n_tau-2)))); % Intermediate constraint point set

% Smoothing spline estimate using GCV for lambda
delta = 2; % spline derivative order
[lambda,Y_hat_est] = GCV(Y_hat,delta,np*2,n_tau*7,N,dt,true);
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lotka_Volterra/Support_Functions/Volterra_multipleParamID_media/figure_1.png" width="60%">
</div>

### Solve Spline\-MHE

The initial guess of $x(0)$ and $\theta$ , the smoothing spline estimate ${{\hat{Y} }}^{est}$ , and the Spline\-MHE hyperparameter choices can now be used to solve the Spline\-MHE NLP to estimate the model initial states $x^{\ast } (0)$ and identify the model parameters $\theta^{\ast }$ . The following code solves the Spline\-MHE NLP:

```matlab
Sol = SplineMHE_Volterra(x0_init,theta_init,Y_hat_est,delta,Kappa,N,dt,ns,nh,np,n_tau)
```

```matlabTextOutput
      solver  :   t_proc      (avg)   t_wall      (avg)    n_eval
callback_fun  |  62.00ms (  1.38ms)  64.85ms (  1.44ms)        45
       nlp_f  |  22.00ms (423.08us)  23.33ms (448.60us)        52
       nlp_g  |   8.00ms (150.94us)  10.26ms (193.55us)        53
  nlp_grad_f  |  28.00ms (608.70us)  29.76ms (646.87us)        46
  nlp_hess_l  | 295.00ms (  6.70ms) 290.68ms (  6.61ms)        44
   nlp_jac_g  |  88.00ms (  1.91ms)  84.95ms (  1.85ms)        46
       total  | 775.00ms (775.00ms) 774.14ms (774.14ms)         1
```
|| |Horizon-1|
|:--:|:--:|:--:|
|1| x*(0)|[1.9956;7.4283]|
|2| θ*|[1.5893;0.6845;2.8168;1.4503]|
|3| Convergence Cost|0.0044|
|4| Solver Iterations|44|
|5| NLP Construction Time (s)|0.2998|
|6| NLP Solve Time (s)|0.7741|


The following code animates the solver iterations. Note that since this is a unobservable\-unidentifiable (UOI) system, there are infinite solutions that yield the exact same output response. It can be seen in the animation that Spline\-MHE was able to converge on a solution that produces the required output response:

```matlab
animate_Volterra(iteration_data,x_star,y_star,Y_hat,N,dt,nh,ns,n_x,n_y);
```

<div align="center">
<img src="https://github.com/ESCL-at-UTD/Spline-MHE/blob/main/Spline-MHE/Examples/Lotka_Volterra/Support_Functions/Volterra_multipleParamID_media/figure_2.png" width="100%">
</div>



</details>