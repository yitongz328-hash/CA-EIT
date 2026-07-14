/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2023, Technical University of Munich
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the University of Munich nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

// Authors: Liding Zhang, Liguo Chen

#include "ompl/geometric/planners/informedtrees/gitstar/ExpressionEvaluation.h"
#include <stack>
#include <string>

namespace ompl
{
    namespace geometric
    {
        namespace gitstar
        {
            ExpressionEvaluation::ExpressionEvaluation(std::string expr, std::vector<double> vars) : expression_(expr), variables_(vars) {
                variables_size_ = variables_.size();
            }
            double add(double a, double b) { return a + b; }
            double neg(double a) { return -a; }
            double sqrt(double a) { 
                return std::sqrt(std::abs(a)); 
            }
            double log(double a) { 
                if (std::abs(a) <= 0.001) {
                    return 0;
                }
                return std::log(std::abs(a)); 
            }
            double sigmoid(double a) { 
                double Dividend = 1;
                double Divisor;
                if (a <= -50) {
                    return 0;
                }
                if (a >= 50) {
                    Divisor = 1;
                } else {
                    Divisor = 1.0 + std::exp(-a);
                }
                
                return Dividend /  Divisor; 
            }
            double sub(double a, double b) { return a - b; }
            double exp(double a) { return std::exp(a); }
            double mul(double a, double b) { return a * b; }
            double mmax(double a, double b) { return std::max(a, b); }
            double mmin(double a, double b) { return std::min(a, b); }
            double lgd(double a, double b) { 
                return std::log(1 + std::abs(a)) / log(1 + std::abs(b));
            }
            double divi(double a, double b) {
                if (b >= 0.0001) {
                    return a / b; 
                } else {
                    return 1;
                }
            }
            double ExpressionEvaluation::getResult() 
            {
                std::stack<std::string> operators;
                std::stack<double> operands;
                size_t i = 0;
                auto size = expression_.size();
                if (size == 0) {
                    return 0;
                }
                while (i < size - 1) {
                    if (expression_[i] == 'a') {
                        operators.push("add");
                        i += 3;
                    } else if (expression_[i] == 'm') {
                        if (expression_[i + 1] == 'a') {
                            operators.push("max");    
                        } else if (expression_[i + 1] == 'u') {
                            operators.push("mul");    
                        } else if (expression_[i + 1] == 'i') {
                            operators.push("min");
                        }
                        i += 3; 
                    } else if (expression_[i] == 'l') {
                        if (expression_[i + 2] == 'g') {
                            operators.push("log"); 
                            i += 3;
                        } else if (expression_[i + 2] == 'd') {
                            operators.push("lgd");
                            i += 3;
                        }
                    } else if (expression_[i] == 'n') {
                        operators.push("neg");
                        i += 3;
                    } else if (expression_[i] == 's') {
                        if (expression_[i + 2] == 'b') {
                            operators.push("sub");
                            i += 3; // move past "sub"
                        } else if (expression_[i + 3] == 't') {
                            operators.push("sqrt");
                            i += 4; // move past "sub"
                        } else if (expression_[i + 3] == 'm') {
                            operators.push("sigmoid");
                            i += 7;
                        }
                    } else if (expression_[i] == 'p') {
                        if (expression_[i + 9] == 'D') {
                            operators.push("protectedDiv");
                            i += 12; // move past "protectedDiv"
                        }
                    } else if (expression_[i] == 'e') {
                        operators.push("exp");
                        i += 3;
                    } else if (expression_[i] == 'x') {
                        if (expression_[i + 1] == '1') {
                            operands.push(variables_[0]);
                            i += 2;
                        }
                        else if (expression_[i + 1] == '2')
                        {
                            operands.push(variables_[1]);
                            i += 2;
                        }
                        else if (expression_[i + 1] == '3')
                        {
                            operands.push(variables_[2]);
                            i += 2;
                        }
                        else if (expression_[i + 1] == '4')
                        {
                            operands.push(variables_[3]);
                            i += 2;
                        }
                        else if (expression_[i + 1] == '5')
                        {
                            operands.push(variables_[4]);
                            i += 2;
                        }
                        else if (expression_[i + 1] == '6')
                        {
                            operands.push(variables_[5]);
                            i += 2;
                        }
                    } else if (expression_[i] == '(') {
                        i++;
                    } else if (isdigit(expression_[i]) || expression_[i] == '-') {
                        // 处理数字和负数
                        std::string operandStr;
                        while (isdigit(expression_[i]) || expression_[i] == '.' || expression_[i] == '-') {
                            operandStr += expression_[i];
                            i++;
                        }
                        operands.push(std::stod(operandStr));
                    } else if (expression_[i] == ',') {
                        i++;
                    } else if (expression_[i] == ')') {
                        std::string op = operators.top();
                        operators.pop();
                        if ((op == "add") || (op == "mul") || (op == "sub") || (op == "protectedDiv") || (op == "max") || (op == "min") || (op == "lgd")) {
                            double val1 = operands.top();
                            operands.pop();

                            double val2 = operands.top();
                            operands.pop();

                            if (op == "add") {
                                operands.push(add(val1, val2));
                            } else if (op == "mul") {
                                operands.push(mul(val1, val2));
                            } else if (op == "sub") {
                                operands.push(sub(val2, val1));
                            } else if (op == "protectedDiv") {
                                operands.push(divi(val2, val1));
                            } else if (op == "max") {
                                operands.push(mmax(val2, val1));
                            } else if (op == "min") {
                                operands.push(mmin(val2, val1));
                            } else if (op == "lgd") {
                                operands.push(lgd(val1, val2));
                            }
                            } else if ((op == "neg") || (op == "sqrt") || (op == "log") || (op == "sigmoid") || (op == "exp")) {
                            double val = operands.top();
                            operands.pop();
                            if (op == "neg") {
                                operands.push(neg(val));
                            } else if (op == "sqrt") {
                                operands.push(sqrt(val));
                            } else if (op == "log") {
                                operands.push(log(val));
                            } else if (op == "sigmoid") {
                                operands.push(sigmoid(val));
                            } else if (op == "exp") {
                                operands.push(exp(val));
                            }
                        }
                        
                        i++;
                    } else {
                        i++;
                    }
                }
                return operands.top();
            }
        }  // namespace gitstar

    }  // namespace geometric

}  // namespace ompl
