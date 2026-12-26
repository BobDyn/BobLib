"""Reuse bicubic values and partials across directional corner queries."""
import argparse
from pathlib import Path


def transform(source):
    old = 'typedef struct {int valid;double key[44];Cell cells[64];} Table;'
    assert old in source
    source = source.replace(old, 'typedef struct {int valid,basisValid;double key[44],q,s,basis[51][6];Cell cells[64];} Table;')
    start = source.index('  for(int component=0;component<51;component++) {', source.index('double ud=q[1]/dq'))
    end = source.index('  memcpy(position,result,36*sizeof(double));', start)
    body = source[start:end]
    cut = body.index('    result[3*component]=')
    computation = body[:cut]
    source = source[:start] + '''  Table *table=&tables[slot];
  if(!table->basisValid || table->q!=q[0] || table->s!=displacement[3]) {
''' + computation + '''    double *basis=table->basis[component];
    basis[0]=((r[3]*u+r[2])*u+r[1])*u+r[0];
    basis[1]=du;basis[2]=dv;basis[3]=duu;basis[4]=duv;basis[5]=dvv;
  }
    table->q=q[0];table->s=displacement[3];table->basisValid=1;
  }
  for(int component=0;component<51;component++) {
    const double *basis=table->basis[component];
    result[3*component]=basis[0];
    result[3*component+1]=basis[1]*ud+basis[2]*vd;
    result[3*component+2]=basis[3]*ud*ud+2*basis[4]*ud*vd+basis[5]*vd*vd+basis[1]*udd+basis[2]*vdd;
  }
''' + source[end:]
    return source

if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('header',type=Path)
    args=parser.parse_args()
    args.header.write_text(transform(args.header.read_text()))
