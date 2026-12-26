"""Retain several exact directional queries inside each immutable corner context."""


def transform(source):
    replacements = {
        'double key[5],value[48];\n  int valid,lock;':
            'double key[8][5],value[8][48];\n  int valid,lock,next,last;',
        'context->valid=0; context->lock=0;':
            'context->valid=0; context->lock=0; context->next=0; context->last=0;',
        '''  if(object->valid && !memcmp(key,object->key,sizeof(key))) {
    result=object->value[(body-1)*12+component-1];
    __atomic_store_n(&object->lock,0,__ATOMIC_RELEASE);
    return result;
  }''':
        '''  for(int offset=0;offset<8;offset++) {
    int slot=(object->last+offset)%8;
    if((object->valid & (1<<slot)) && !memcmp(key,object->key[slot],sizeof(key))) {
      result=object->value[slot][(body-1)*12+component-1];
      object->last=slot;
      __atomic_store_n(&object->lock,0,__ATOMIC_RELEASE);
      return result;
    }
  }''',
        '''  memcpy(object->key,key,sizeof(key));
  memcpy(object->value,value,sizeof(value));
  object->valid=1;''':
        '''  int slot=object->next;
  memcpy(object->key[slot],key,sizeof(key));
  memcpy(object->value[slot],value,sizeof(value));
  object->valid|=1<<slot;
  object->last=slot;object->next=(slot+1)%8;''',
    }
    for old, new in replacements.items():
        if source.count(old)!=1:
            raise ValueError('Unexpected corner-context implementation')
        source=source.replace(old,new)
    return source
