"""Specialize the generated motor's two-column linear interpolation wrapper.

Interpolation order, endpoint extrapolation and mutable calibration are retained.
The source wrapper must call MSL Vectors.interpolate with iLast equal to one.
"""

import re


def transform(source):
    pattern = r"(modelica_real (omc_\w+_motor_motor_interp1)\(threadData_t \*threadData, real_array _tbl, modelica_real _xq\)\n\{)(.*?)(\n\})"
    count = 0

    def patch(match):
        nonlocal count
        body = match[3]
        expected = "omc_Modelica_Math_Vectors_interpolate(threadData, tmp1, tmp3, _xq, ((modelica_integer) 1), NULL)"
        if expected not in body or body.count("index_alloc_real_array(") != 2:
            raise ValueError("Unsupported motor interpolation wrapper")
        count += 1
        return (
            match[1]
            + r"""
  if(_tbl.ndims!=2 || _tbl.dim_size[1]!=2 || _tbl.dim_size[0]<1)
    throwStreamPrint(threadData,"Invalid motor loss table shape");
  const double *table=(const double*)_tbl.data;
  long count=_tbl.dim_size[0],i=0;
  if(count==1) return table[1];
  while(i<count-2 && _xq>=table[2*(i+1)]) i++;
  double x1=table[2*i],x2=table[2*(i+1)];
  if(!(x2>x1)) throwStreamPrint(threadData,"Motor loss table breakpoints must increase");
  return table[2*i+1]+((table[2*(i+1)+1]-table[2*i+1])*(_xq-x1))/(x2-x1);
"""
            + match[4]
        )

    result = re.sub(pattern, patch, source, flags=re.S)
    if count != 1:
        raise ValueError("Expected one motor interpolation wrapper")
    return result
