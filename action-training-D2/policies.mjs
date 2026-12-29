// Inference for the four S8 checkpoints, with one set of scratch buffers per controller.
// Angles are in radians, the planner and extension trims use millimeters.
const clip=(v,min,max)=>v<min?min:v>max?max:v
const f32=Math.fround
class Network {
  constructor(params) {
    this.layers=[]
    for(let i=0;i<6;i+=2) {
      const b=Float32Array.from(params[i+1])
      this.layers.push({w:Float32Array.from(params[i]),b,out:new Float32Array(b.length)})
    }
  }
  infer(input) {
    let x=input
    for(let k=0;k<3;k++) {
      const {w,b,out}=this.layers[k]
      for(let i=0,j=0;i<b.length;i++) {
        let sum=0
        for(let t=0;t<x.length;t++) sum+=w[j++]*x[t]
        const v=f32(f32(sum)+b[i])
        out[i]=k<2?Math.tanh(v):v
      }
      x=out
    }
    return x
  }
}

export class Balance {
  constructor(nets,scene) {
    this.free=scene===2
    this.net=new Network(this.free?nets.fluid:nets.policy)
    this.extra=this.free?new Network(nets.swing):null
    this.on=true
    this.leg=this.rate=this.blend=this.drift=0
    this.action=new Float64Array(this.free?3:2)
    this.state=new Float64Array(2)
    this.obs=new Float32Array(this.free?18:8)
    this.correction=new Float64Array(12)
  }
  step(d,step,ref,manual=false,steer=0) {
    const st=this.state,a=this.action
    if(step%10===0) {
      const q=d.qpos,v=d.qvel,g=d.sensordata,o=this.obs
      const w=q[3],x=q[4],y=q[5],z=q[6]
      o[0]=60*(w*x+y*z)
      o[1]=60*(w*y-x*z)
      o[2]=1.6*g[3];o[3]=1.6*g[4]
      o[4]=st[0];o[5]=st[1]
      // Four knee velocities in the rigid-foot model. Every leg has three axes.
      o[6]=.11*(v[8]-v[11]+v[14]-v[17])
      o[7]=.11*(v[8]+v[11]-v[14]-v[17])
      if(this.free) {
        for(let j=0;j<4;j++) {
          o[8+j*2]=(ref[j*3+1]-.72)*3
          o[9+j*2]=(ref[j*3+2]+1.22)*6
        }
        o[16]=this.leg/8;o[17]=this.rate
      }
      for(let i=0;i<o.length;i++) o[i]=clip(o[i],-4,4)
      const u=this.net.infer(o)
      if(this.extra) {
        this.blend+=.065*(steer-this.blend)
        const other=this.extra.infer(o)
        for(let i=0;i<u.length;i++) u[i]=f32(f32(this.blend)*u[i])+f32(f32(1-this.blend)*other[i])
      }
      for(let i=0;i<a.length;i++) a[i]=this.on?clip(u[i],-1,1):0
    }
    st[0]+=.008*(a[0]-st[0])
    st[1]+=.008*(a[1]-st[1])
    if(this.free) {
      // Reject DC velocity bias, holding extension during manual and idle periods.
      this.rate+=.025*((manual?0:a[2])-this.rate)
      if(!manual) {
        this.drift+=(this.rate-this.drift)*(.001/2.5)
        this.leg=clip(this.leg+.036*(this.rate-this.drift),-12,6)
      }
    }
    for(let j=0;j<4;j++) {
      const delta=(j%2?-st[0]:st[0])+(j<2?-st[1]:st[1])
      this.correction[3*j+1]=-.060*delta-.010*this.leg
      this.correction[3*j+2]= .114*delta+.019*this.leg
    }
    return this.correction
  }
}

// The calibrated sensor model starts from the exported NumPy PCG64 state.
// Generate standard normals with 256 equal-area strips, including a tail sampler.
const boundary=3.6541528853610088
const density=x=>Math.exp(-.5*x*x)
const area=.004928673233974655
const edges=new Float64Array(256)
const pdf=new Float64Array(256)
edges[255]=boundary;pdf[255]=density(boundary)
for(let i=254;i>0;i--) {
  pdf[i]=pdf[i+1]+area/edges[i+1]
  edges[i]=Math.sqrt(-2*Math.log(pdf[i]))
}
edges[0]=area/pdf[255];pdf[0]=1

class Noise {
  constructor(calibration) {
    this.s=BigInt(calibration.state)
    this.inc=BigInt(calibration.increment)
  }
  next() {
    const s=this.s=BigInt.asUintN(128,this.s*47026247687942121848144207491837523525n+this.inc)
    const v=BigInt.asUintN(64,(s>>64n)^s),r=s>>122n
    return BigInt.asUintN(64,(v>>r)|(v<<(64n-r)))
  }
  uniform(){return Number(this.next()>>11n)/9007199254740992}
  normal() {
    for(;;) {
      const word=this.next()
      const i=Number(word&255n)
      const mag=Number((word>>9n)&((1n<<52n)-1n))
      const x=mag/4503599627370496*edges[i]
      if(x<(i===0?boundary:i===1?0:edges[i-1])) return word&256n?-x:x
      if(i===0) {
        for(;;) {
          const u=-Math.log1p(-this.uniform())/boundary
          const v=-Math.log1p(-this.uniform())
          if(v*2>u*u) return mag&256?-boundary-u:boundary+u
        }
      }
      if(pdf[i]+(pdf[i-1]-pdf[i])*this.uniform()<density(x)) return word&256n?-x:x
    }
  }
}

const count=4096/(2*Math.PI)
function roundEven(x) {
  const base=Math.floor(x)
  return x-base===.5?base+(base&1):Math.round(x)
}
class Bus {
  constructor(calibration) {
    this.cal=calibration
    this.noise=new Noise(calibration)
    this.random=new Float64Array(39)
  }
  sample(goal,q,v,effort,gyro,out) {
    const {scale,bias,sigma,encoder}=this.cal
    const z=this.random
    for(let i=0;i<39;i++)z[i]=this.noise.normal()
    for(let i=0;i<12;i++) {
      const joint=i%3,leg=Math.floor(i/3)
      const side=joint===0&&(leg&1)?-1:1
      const offset=leg*15+joint
      const raw=Math.abs(effort[i])*scale[i]+.20*Math.min(1,Math.abs(v[i])/4.7124)+bias[i]+sigma*z[i]
      const amps=Math.max(0,roundEven(raw/.01)*.01)
      const angle=roundEven(q[i]*count+encoder[i]+.33*z[12+i])/count
      const speed=roundEven((v[i]+.052*z[24+i])/.04)*.04
      out[offset]=clip((roundEven(goal[i]*count)-roundEven(angle*count))*side/8,-4,4)
      out[offset+3]=clip((angle*side-(joint===1?.72:joint===2?-1.22:0))*(joint===1?3:5),-4,4)
      out[offset+6]=clip(speed*side*.65,-4,4)
      out[offset+9]=clip(amps*3,-4,4)
      out[offset+12]=clip((gyro[joint]+z[36+joint]*.015)*1.8,-4,4)
    }
    return this.cal.lag+Number(this.noise.uniform()<.045)
  }
}

export class Support {
  constructor(nets) {
    this.every=10
    this.i=this.samples=this.command=this.height=0
    this.ready=false;this.trim=true
    this.score=new Float64Array(4)
    this.loaded=[false,false,false,false]
    this.prob=new Float64Array(4)
    this.corr=new Float64Array(12)
    this.net=new Network(nets.footnet)
    this.bus=new Bus(nets.sensor)
    this.queue=Array.from({length:4},()=>new Float32Array(60))
    this.hist=Array.from({length:4},()=>new Float32Array(75))
    this.received=0
  }
  observe(target,angle,velocity,ctrl,gyro) {
    if((this.i-1)%10!==0)return
    const n=this.received
    const lag=this.bus.sample(target,angle,velocity,ctrl,gyro,this.queue[n%4])
    const x=this.queue[Math.max(n-lag,0)%4]
    for(let leg=0;leg<4;leg++) {
      const h=this.hist[leg]
      if(n) h.copyWithin(15,0,60)
      for(let j=0;j<15;j++) h[j]=x[leg*15+j]
      if(!n)for(let k=15;k<75;k+=15)h.copyWithin(k,0,15)
      const u=this.net.infer(h)
      const p=f32(1/f32(1+f32(Math.exp(-clip(u[0],-20,20)))))
      this.prob[leg]=p
      this.loaded[leg]=this.loaded[leg]?p>.35:p>=.65
      this.score[leg]=clip(4*u[1],0,9)
    }
    this.received++
  }
  step(targetPlusCorr,angle,gyro,stationary) {
    if(this.i%10===0) {
      this.samples=stationary?this.samples+1:0
      this.ready=this.samples>=20&&Math.hypot(gyro[0],gyro[1],gyro[2])<.4
      const s=this.score
      if(!stationary||!this.trim)this.command=0
      else if(this.ready&&s[0]+s[1]+s[2]+s[3]>5) {
        const diff=-(s[0]-s[1]-s[2]+s[3])*.25
        if(Math.abs(diff)>.4)this.command=clip(this.command+.01*clip(2.6*diff,-9,9),-10,10)
      }
    }
    this.i++
    this.height+=clip(this.command-this.height,-.02,.02)
    for(let j=0;j<4;j++) {
      const h=(j===0||j===3)?this.height:-this.height
      this.corr[3*j+1]=-.010*h;this.corr[3*j+2]=.019*h
    }
    return this.corr
  }
}
