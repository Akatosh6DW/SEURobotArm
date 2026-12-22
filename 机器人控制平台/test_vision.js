"use strict";
const test=require("node:test");
const assert=require("node:assert/strict");
const {findTargets}=require("./vision.js");

function detect(rows,minArea=1,tolerance=0){
  const pixels={"#":[255,0,0,255],".":[0,0,0,255],x:[255,0,0,0],a:[252,4,0,255]};
  const data=Uint8ClampedArray.from([...rows.join("")].flatMap(c=>pixels[c]));
  return findTargets({width:rows[0].length,height:rows.length,data},[255,0,0],tolerance,minArea);
}

test("sort by area and measure non-rectangular centroid and bounds",()=>{
  const targets=detect(["#..##","...#."]);
  assert.equal(targets.length,2);
  assert.deepEqual(targets[0],{x:10/3,y:1/3,left:3,right:4,top:0,bottom:1,area:3});
  assert.equal(targets[1].area,1);
});
test("opposite edges and diagonal pixels stay separate",()=>{
  assert.equal(detect(["..#","#..",".#."]).length,3);
});
test("ignore transparent pixels and filter small regions",()=>{
  assert.deepEqual(detect(["#x#"],2),[]);
  assert.equal(detect(["##.#"],2).length,1);
});
test("include the RGB distance boundary",()=>{
  assert.equal(detect(["#a"],1,4)[0].area,1);
  assert.equal(detect(["#a"],1,5)[0].area,2);
});
test("support empty and full images",()=>{
  assert.deepEqual(detect(["..."]),[]);
  assert.deepEqual(detect(["##","##"]),[{x:.5,y:.5,left:0,right:1,top:0,bottom:1,area:4}]);
});
