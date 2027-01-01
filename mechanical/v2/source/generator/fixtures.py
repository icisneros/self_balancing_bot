"""A1-E baseline refinements. Change the editable fixture features before the final wall boolean."""
def finish(boss,cuts,data,shift,V,cap_supports,cap_slots,buck_slots):
    # Reorient the C1 cradle about its center. The leads now face the VM block.
    def turn(s):
        t=s.copy()
        t.rotate(V(0,-.67,102.84),V(1,0,0),180)
        return shift(t,y=11)
    boss.extend(turn(s) for s in cap_supports)
    cuts.extend(turn(s) for s in cap_slots)
    for g in ('VMCap','CapTie'):
        data[g]=[(turn(t),c) for t,c in data[g]]
    # Buck bridge sits between fences with .5 mm at either end.
    for g in ('BuckBridge','BuckTie'):
        data[g]=[(shift(t,z=-.5),c) for t,c in data[g]]
    cuts.extend(shift(s,z=-.5) for s in buck_slots)
    # Leave both VM screwdriver axes clear. These are detachable routing examples.
    import Part,math
    for g in ('Wire3','Wire4','Wire5','Wire6'):
        s,c=data[g][0]
        pieces=s.Solids
        if g in ('Wire3','Wire4'):
            def guide(p,j):
                w=max(0,min(1,(j-5)/7,(25-j)/9))
                return p-V(0,9.5*(1-math.cos(w*math.pi))/2,0)
            for j in range(5,25):
                a=guide(pieces[j].Faces[2].CenterOfMass,j)
                v=guide(pieces[j].Faces[1].CenterOfMass,j+1)-a
                pieces[j]=Part.makeCylinder(.75,v.Length,a,v)
        # End each illustrative segment at the mating bend.
        for t,_ in data['Bends']:
            if pieces[-1].BoundBox.intersect(t.BoundBox):
                pieces[-1]=pieces[-1].cut(t)
        data[g]=[(Part.makeCompound(pieces),c)]
